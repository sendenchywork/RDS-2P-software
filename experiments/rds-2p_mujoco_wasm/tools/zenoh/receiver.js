import { Config, Session, SampleKind } from "@eclipse-zenoh/zenoh-ts";

let prefix;
let presenceToken;
let session;
let cameraCanvas;

function failed(error) {
  self.postMessage({ type: "lost", reason: error.message || String(error) });
}

async function checkLink() {
  try {
    // info() requires a reply from the Remote API, even on an idle ROS topic.
    await session.info();
    setTimeout(checkLink, 1000);
  } catch (error) { failed(error); }
}

async function connect(locator, name) {
  const owner = Array.from(crypto.getRandomValues(new Uint8Array(16)), b => b.toString(16).padStart(2, "0")).join("");
  prefix = `rds2p/sim/${name}/${owner}`;
  session = await Session.open(new Config(locator, 2000));
  await session.declareSubscriber(prefix + "/motors/commands", { handler(sample) {
    try {
      const bytes = sample.payload();
      if (bytes.len() > 16384) throw new Error("MotorCommands больше 16 КиБ");
      const message = JSON.parse(bytes.toString());
      self.postMessage({ type: "command", message });
    } catch (error) {
      self.postMessage({ type: "invalid", reason: error.message });
    }
  } });
  self.postMessage({ type: "subscribed" });
  await session.liveliness().declareSubscriber(prefix + "/ready", {
    history: true,
    handler: sample => self.postMessage({ type: "adapter", online: sample.kind() === SampleKind.PUT }),
  });
  presenceToken = await session.liveliness().declareToken(`rds2p/clients/${name}/${owner}`);
  setTimeout(checkLink, 1000);
}

self.onmessage = async ({ data }) => {
  try {
    if (data.type === "connect") await connect(data.locator, data.name);
    if (data.type === "state") {
      await session.put(prefix + "/joint_states", JSON.stringify(data.state), { encoding: "application/json" });
      self.postMessage({ type: "sent" });
    }
    if (data.type === "frame") {
      try {
        cameraCanvas ??= new OffscreenCanvas(data.width, data.height);
        const pixels = new ImageData(new Uint8ClampedArray(data.buffer), data.width, data.height);
        cameraCanvas.getContext("2d").putImageData(pixels, 0, 0);
        const jpeg = await cameraCanvas.convertToBlob({ type: "image/jpeg", quality: 0.8 });
        await session.put(prefix + "/camera/jpeg", new Uint8Array(await jpeg.arrayBuffer()), {
          encoding: "image/jpeg", attachment: String(data.time),
        });
        self.postMessage({ type: "frameSent" });
      } catch (error) {
        self.postMessage({ type: "frameSent", reason: "Камера: " + error.message });
      }
    }
  } catch (error) { failed(error); }
};
self.postMessage({ type: "ready" });
