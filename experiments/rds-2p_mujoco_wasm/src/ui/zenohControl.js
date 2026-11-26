const workerUrl = new URL("../../tools/zenoh/dist/receiver.js", import.meta.url);

function browserName() {
  const key = "rds2p.simulationName";
  const generated = "pc_" + Array.from(crypto.getRandomValues(new Uint8Array(8)), b => b.toString(16).padStart(2, "0")).join("");
  try {
    const saved = localStorage.getItem(key);
    if (saved && /^pc_[0-9a-f]{16}$/.test(saved)) return saved;
    localStorage.setItem(key, generated);
  } catch { /* Storage can be disabled in a private profile. */ }
  return generated;
}

export function initZenohControl(sim, onModeChange) {
  const panel = document.getElementById("zenoh-panel");
  const input = document.getElementById("zenoh-url");
  const button = document.getElementById("zenoh-toggle");
  const status = document.getElementById("zenoh-status");
  const receipt = document.getElementById("zenoh-command");
  const camera = document.getElementById("zenoh-camera");
  const cameraStatus = document.getElementById("zenoh-camera-status");
  const query = new URLSearchParams(location.search);
  const name = query.get("sim") ?? browserName();
  const validName = /^[a-z][a-z0-9_]{0,31}$/.test(name);
  document.getElementById("zenoh-topic").textContent = validName ? "/sim/" + name + "/motors/commands" : "Некорректное имя sim";
  const protocol = location.protocol === "https:" ? "wss:" : "ws:";
  input.value = query.get("zenoh") || `${protocol}//${location.hostname}:10000`;
  button.disabled = !sim.player;
  let worker, timer, locator;
  let received = 0;

  function disposeLink() {
    clearTimeout(timer);
    worker?.terminate();
    worker = null;
    sim.onExternalState = null;
    sim.onExternalCameraFrame = null;
  }

  function openLink() {
    status.textContent = "Подключение…";
    const link = new Worker(workerUrl, { type: "module" });
    worker = link;
    let sending = false;
    let online = false;
    let sendingFrame = false;
    let lastFrame = -Infinity;

    function retry(reason) {
      if (worker !== link) return;
      disposeLink();
      status.textContent = "Нет связи · повтор через 2 с";
      receipt.textContent = reason;
      timer = setTimeout(openLink, 2000);
    }
    timer = setTimeout(() => retry("Remote API не ответил за 8 с"), 8000);
    link.onerror = () => retry("Ошибка загрузки клиента. Проверьте сборку tools/zenoh и адрес сервера.");
    link.onmessage = ({ data }) => {
      if (worker !== link) return;
      switch (data.type) {
        case "ready":
          link.postMessage({ type: "connect", locator, name });
          break;
        case "subscribed":
          clearTimeout(timer);
          status.textContent = "Ожидание адаптера или освобождения имени " + name;
          break;
        case "adapter":
          online = data.online;
          if (!online) {
            status.textContent = "Zenoh · ожидание ROS-адаптера";
            receipt.textContent = "Удерживаю цели";
            sim.onExternalState = null;
            sim.onExternalCameraFrame = null;
            break;
          }
          status.textContent = "Внешнее управление · Zenoh подключён · ROS 2 готов";
          receipt.textContent = "Ожидаю MotorCommands";
          sim.onExternalState = state => {
            if (sending) return;
            sending = true;
            link.postMessage({ type: "state", state });
          };
          sim.onExternalCameraFrame = (pixels, width, height, time) => {
            if (!camera.checked || sim.paused || sendingFrame ||
                (time >= lastFrame && time - lastFrame < 0.5)) return;
            const buffer = pixels.slice().buffer;
            lastFrame = time;
            sendingFrame = true;
            link.postMessage({ type: "frame", width, height, time, buffer }, [buffer]);
          };
          break;
        case "command":
          try {
            if (!online) throw new Error("Ожидание ROS-адаптера");
            sim.acceptMotorCommands(data.message);
            receipt.textContent = `Принято ${++received} · ID ${data.message.commands.map(c => c.motor_id).join(", ")}`;
          } catch (error) { receipt.textContent = "Отклонено · " + error.message; }
          break;
        case "invalid": receipt.textContent = "Отклонено · " + data.reason; break;
        case "sent": sending = false; break;
        case "frameSent":
          sendingFrame = false;
          cameraStatus.textContent = data.reason || "";
          break;
        case "lost": retry(data.reason); break;
      }
    };
  }

  function setMode(external) {
    sim.setExternalControl(external);
    onModeChange(external);
    for (const id of ["toolbar", "command-buttons", "pose-drawer", "robot-connection"]) {
      document.getElementById(id).inert = external;
    }
    input.disabled = external;
    camera.disabled = !external;
    if (!external) cameraStatus.textContent = "";
    button.textContent = external ? "Вернуть локальное управление" : "Передать управление ROS 2";
  }

  function local() {
    disposeLink();
    setMode(false);
    status.textContent = "Локальное управление";
    receipt.textContent = "";
  }

  function start() {
    try {
      if (!validName) throw new Error("Имя sim: от 1 до 32 символов a–z, 0–9, _, первый символ — буква");
      const url = new URL(input.value.trim());
      if (!["ws:", "wss:"].includes(url.protocol) || url.pathname !== "/" ||
          url.username || url.password || url.search || url.hash) {
        throw new Error("Введите адрес вида ws://192.168.1.20:10000");
      }
      if (location.protocol === "https:" && url.protocol !== "wss:") {
        throw new Error("Для страницы HTTPS нужен адрес wss://");
      }
      locator = url.protocol.slice(0, -1) + "/" + url.host;
      setMode(true);
      openLink();
    } catch (error) {
      local();
      receipt.textContent = error.message;
    }
  }

  button.onclick = () => sim.externalMotors ? local() : start();
  window.addEventListener("pagehide", local);
  if (query.has("zenoh")) {
    panel.open = true;
    if (sim.player) start();
    else receipt.textContent = "Сцена MuJoCo не загрузилась";
  }
}
