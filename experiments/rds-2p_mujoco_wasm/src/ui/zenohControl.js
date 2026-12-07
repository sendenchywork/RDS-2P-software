export function initZenohControl(sim, onModeChange) {
  const input = document.getElementById('zenoh-url');
  const button = document.getElementById('zenoh-toggle');
  const rearm = document.getElementById('zenoh-rearm');
  const status = document.getElementById('zenoh-status');
  const receipt = document.getElementById('zenoh-command');
  const camera = document.getElementById('zenoh-camera');
  const query = new URLSearchParams(location.search);
  let client, control, feedback, health, busy = false, previousMode = false, operation = 0, cleaning, lastClientSnapshot;
  let namespace = query.get('namespace') ?? (query.has('sim') ? '/sim/' + query.get('sim') : '/sim/panda');
  let protectedConnection = false;
  input.value = query.get('zenoh') || `${location.protocol === 'https:' ? 'wss:' : 'ws:'}//${location.hostname}:10000`;
  button.disabled = !sim.player; camera.disabled = true;
  const configuration = fetch('./assets/ros/browser-config.json').then(response => response.ok ? response.json() : null).then(config => {
    if (!config) return;
    if (!query.has('namespace') && !query.has('sim')) namespace = config.namespace;
    if (!query.get('zenoh')) input.value = config.endpoint.replace(/^(wss?)\//, '$1://');
    if (config.authRequired === true) {
      protectedConnection = true;
      input.value = `wss://${location.host}`;
      document.getElementById('zenoh-connection-fields').hidden = true;
      document.getElementById('zenoh-secure-note').hidden = false;
    }
  }).catch(() => {}).finally(() => { document.getElementById('zenoh-topic').textContent = namespace + '/motors/commands'; });
  function render(snapshot = { state: 'LOCAL', enabled: false, connected: false, metrics: {} }) {
    const external = snapshot.enabled;
    if (external !== previousMode) { previousMode = external; onModeChange(external); }
    for (const id of ['toolbar', 'command-buttons', 'pose-drawer', 'robot-connection']) document.getElementById(id).inert = external;
    input.disabled = external || busy;
    button.disabled = (busy && !client) || !sim.player;
    button.textContent = external ? 'Вернуть локальное управление' : busy && client ? 'Отменить подключение' : 'Передать управление ROS 2';
    rearm.hidden = !external;
    rearm.disabled = busy || !snapshot.connected || sim.paused;
    camera.disabled = !feedback;
    const labels = { LOCAL: 'Локальное управление', WAITING_COMMAND: 'Ожидаю новую команду ROS 2', ACTIVE: 'Внешнее управление активно', LINK_LOST: 'Связь потеряна · требуется повторное разрешение', PAUSED: 'Пауза · команды не принимаются' };
    status.textContent = labels[snapshot.state];
    if (external) receipt.textContent = `Принято ${snapshot.metrics.accepted ?? 0} · отклонено ${snapshot.metrics.rejected ?? 0}` + (snapshot.lastError ? ' · Отклонено: ' + snapshot.lastError : '');
  }
  function local() {
    operation++;
    if (cleaning) return cleaning;
    const oldControl = control, oldClient = client, oldFeedback = feedback, oldHealth = health;
    control = null; client = null; feedback = null; health = null;
    cleaning = (async () => {
      await oldControl?.close(); await oldFeedback?.close(); await oldHealth?.close(); await oldClient?.close();
      if (oldClient) lastClientSnapshot = oldClient.snapshot();
      receipt.textContent = ''; render();
      return lastClientSnapshot;
    })().finally(() => { cleaning = null; });
    return cleaning;
  }
  async function start() {
    const token = ++operation;
    try {
      await cleaning; await configuration;
      if (token !== operation) return;
      if (protectedConnection && location.protocol !== 'https:') throw new Error('Откройте защищённую HTTPS-страницу Панды');
      const url = new URL(protectedConnection ? `wss://${location.host}` : input.value.trim());
      if (!['ws:', 'wss:'].includes(url.protocol) || url.username || url.password || url.pathname !== '/' || url.search || url.hash) throw new Error('Введите адрес ws://host:port или wss://host:port');
      if (location.protocol === 'https:' && url.protocol !== 'wss:') throw new Error('Для страницы HTTPS нужен адрес wss://');
      status.textContent = 'Подключение к Zenoh…';
      const native = await import('../../tools/zenoh/dist/native.js');
      const load = async file => { const response = await fetch('./assets/ros/' + file); if (!response.ok) throw new Error('Не подготовлены ROS-ресурсы браузера: ' + file); return response.json(); };
      const codecs = await native.createRosCodecs(await load('schemas.json'), { rosManifest: await load('ros-manifest.json') });
      if (token !== operation) return;
      client = native.createRosClient({ endpoint: url.protocol.slice(0, -1) + '/' + url.host, namespace, codecs });
      control = native.createRosMotorControl(sim, client, { onChange: render, canArm: () => health?.snapshot().available === true,
        onError(error) { receipt.textContent = 'Отклонено · ' + error.message; } });
      health = await native.createBridgeHealth(client, { onChange(state) { if (!state.available) control?.linkLost(); },
        onError(error) { receipt.textContent = error.message; } });
      if (busy) { button.disabled = false; button.textContent = 'Отменить подключение'; }
      await client.connect();
      if (token !== operation) return;
      await health.waitAvailable();
      if (token !== operation) return;
      const nextFeedback = await native.createRosFeedback(sim, client, { onError(error) { receipt.textContent = error.message; } });
      if (token !== operation) { await nextFeedback.close(); return; }
      feedback = nextFeedback;
      if (camera.checked) await feedback.setCameraEnabled(true);
      await control.arm();
    } catch (error) { if (token === operation) { await local(); receipt.textContent = error.message; } }
  }
  async function action(callback) {
    if (busy) return;
    busy = true; button.disabled = true; rearm.disabled = true;
    let failure;
    try { await callback(); } catch (error) { failure = error; }
    finally { busy = false; render(control?.snapshot()); if (failure) receipt.textContent = failure.message; }
  }
  button.onclick = () => { if (busy) { if (client) void local(); return; } void action(() => control?.snapshot().enabled ? local() : start()); };
  rearm.onclick = () => action(() => control.arm());
  camera.onchange = () => { void feedback?.setCameraEnabled(camera.checked).catch(error => { camera.checked = false; receipt.textContent = error.message; }); };
  window.addEventListener('pagehide', () => { void local(); });
  sim.rosControl = { snapshot: () => control?.snapshot() ?? { state: 'LOCAL', enabled: false },
    clientSnapshot: () => client?.snapshot() ?? lastClientSnapshot, arm: () => control.arm(), local,
    connect: start, controller: () => control, client: () => client, feedback: () => feedback,
    feedbackSnapshot: () => feedback?.snapshot(), bridgeSnapshot: () => health?.snapshot() };
  if (query.has('zenoh') && sim.player) { document.getElementById('zenoh-panel').open = true; void action(start); }
}
