"use strict";
importScripts("kdTree.js", "volume.js", "planning.js?v=lab2");
self.onmessage = ({ data }) => {
  const { map, method, pad, speed } = data;
  self.postMessage(Planning.plan(map, method, pad, speed));
};
