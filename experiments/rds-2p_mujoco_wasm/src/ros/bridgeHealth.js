// Stock ROS2DDS 1.10.2 plugin token, declared independently of application topics:
// https://github.com/eclipse-zenoh/zenoh-plugin-ros2dds/blob/1.10.2/zenoh-plugin-ros2dds/src/liveliness_mgt.rs#L25
export async function createBridgeHealth(client, { onChange, onError } = {}) {
  const tokens = new Set();
  let closed = false, revision = 0;
  const snapshot = () => ({ available: !closed && tokens.size > 0 && client.snapshot().state === 'CONNECTED', tokens: [...tokens].sort(), revision });
  const notify = () => { revision++; try { onChange?.(snapshot()); } catch {} };
  const remove = client.onState(connection => {
    if (connection.state !== 'CONNECTED') { tokens.clear(); notify(); }
  });
  let handle;
  try {
    handle = await client.watchLiveliness({ key: '@/*/@ros2_lv', history: true,
      onMessage(_bytes, metadata) {
        if (closed) return;
        if (metadata.kind === 'put') {
          if (tokens.size >= 128 && !tokens.has(metadata.key)) throw new Error('Bridge token limit exceeded');
          tokens.add(metadata.key);
        } else tokens.delete(metadata.key);
        notify();
      }, onError(error) { tokens.clear(); notify(); try { onError?.(error); } catch {} },
    });
  } catch (error) { remove(); throw error; }
  return Object.freeze({
    snapshot,
    async waitAvailable(timeoutMs = 15000) {
      const deadline = performance.now() + timeoutMs;
      while (!snapshot().available) {
        if (closed || performance.now() >= deadline) throw new Error('ROS2DDS bridge is unavailable');
        await new Promise(resolve => setTimeout(resolve, 50));
      }
      return snapshot();
    },
    async close() { if (closed) return; closed = true; remove(); tokens.clear(); await handle.close(); },
  });
}
