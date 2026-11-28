const path = require('node:path');
module.exports = {
  mode: 'production',
  entry: path.join(__dirname, 'browser.js'),
  experiments: { asyncWebAssembly: true, outputModule: true },
  output: { module: true, path: path.resolve(__dirname, '../../build/ros2-client-tests-bundle'), filename: 'browser.js', publicPath: '/dist/' },
  resolve: { modules: [path.resolve(__dirname, '../../experiments/rds-2p_mujoco_wasm/node_modules'), 'node_modules'] },
};
