const path = require('node:path');

module.exports = {
  mode: 'production',
  entry: { spike: './browser.js', demo: './demo-browser.js' },
  experiments: { asyncWebAssembly: true, outputModule: true },
  output: {
    module: true,
    library: { type: 'module' },
    path: path.resolve(__dirname, 'dist'),
    filename: '[name].js',
  },
};
