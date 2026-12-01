// Application registrations; transport and schemas contain no motor-specific routing.
export function motorBindings(handler, onError) {
  return [{ name: 'motors', direction: 'subscribe', topic: 'motors/commands',
    type: 'ftservo_ros/msg/MotorCommands', profile: 'control', handler, onError }];
}

export function feedbackBindings() {
  return [
    { name: 'joint_states', direction: 'publish', topic: 'joint_states', type: 'sensor_msgs/msg/JointState', profile: 'telemetry' },
    { name: 'image', direction: 'publish', topic: 'camera/image_raw/compressed', type: 'sensor_msgs/msg/CompressedImage', profile: 'image' },
  ];
}
