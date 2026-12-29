# roslib.js

[roslib](https://github.com/RobotWebTools/roslibjs) 2.1.0 and its dependencies in one file, so
the dashboard works without internet. roslib is under the BSD license in `roslib.LICENSE`. It
includes bson (Apache-2.0) and cbor2, eventemitter3, fast-png and uuid (MIT).

To update it, with Node.js installed:

```bash
npm install roslib@2.1.0 esbuild
echo 'export { Ros, Topic, Service, Action, Param } from "roslib";' > entry.js
echo 'export default {};' > empty.js
npx esbuild entry.js --bundle --format=esm --minify --alias:ws=./empty.js --outfile=roslib.js
```

`ws` is only for Node.js, and a browser does not load a page that imports it.
