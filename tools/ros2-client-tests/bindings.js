export function baseBindings(namespace, state) {
  const absolute = namespace.replace(/\/nested\/sim$/, '') + '/absolute';
  return [
    ...['from_ros/one', 'from_ros/two', absolute].map((topic, index) => ({
      name: 'input' + index, direction: 'subscribe', topic, type: 'std_msgs/msg/String', profile: 'test_reliable',
      handler(message, metadata) { state.received[index].push({ data: message.data, topic: metadata.topic, key: metadata.key }); },
    })),
    ...['to_ros/one', 'to_ros/two'].map((topic, index) => ({
      name: 'output' + index, direction: 'publish', topic, type: 'std_msgs/msg/String', profile: 'test_reliable',
    })),
  ];
}

// These lists are independent of transport, SDK worker and server configuration.
export function stringExtension(ack, observed) {
  return [
    { name: 'ack', direction: 'publish', topic: 'extension_string_ack', type: 'std_msgs/msg/String' },
    { name: 'input', direction: 'subscribe', topic: 'extension_string', type: 'std_msgs/msg/String',
      handler(message) { observed.push(message.data); return ack().publish({ data: 'ack:' + message.data }); } },
  ];
}
export function typeExtension(ack, observed) {
  return [
    { name: 'ack', direction: 'publish', topic: 'extension_type_ack', type: 'browser_test_interfaces/msg/Envelope' },
    { name: 'input', direction: 'subscribe', topic: 'extension_type', type: 'browser_test_interfaces/msg/Envelope',
      handler(message) {
        observed.push({ token: String(message.token), nestedX: message.payload.x, data: Array.from(message.data) });
        return ack().publish({ ...message, token: message.token + 1n });
      } },
  ];
}
