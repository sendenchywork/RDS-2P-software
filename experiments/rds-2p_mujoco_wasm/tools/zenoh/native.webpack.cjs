const path = require('node:path');
module.exports = {
  mode: 'production', entry: path.join(__dirname, 'native.js'),
  experiments: { asyncWebAssembly: true, outputModule: true },
  output: { module: true, library: { type: 'module' }, path: path.join(__dirname, 'dist'), filename: 'native.js' },
  resolve: { modules: [path.resolve(__dirname, '../../node_modules'), 'node_modules'] },
};
