const path = require('node:path');
module.exports = {
  mode: 'production',
  entry: path.join(__dirname, 'browser.js'),
  output: { path: path.resolve(__dirname, '../../../build/ros2-schema-tests-bundle'), filename: 'browser.js' },
  resolve: { modules: [path.resolve(__dirname, '../../../experiments/rds-2p_mujoco_wasm/node_modules'), 'node_modules'] },
};
