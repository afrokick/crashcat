import { box, createWorld, createWorldSettings, registerShapes, triangleMesh, updateWorld } from '../../dist/index.js';

registerShapes([box.def, triangleMesh.def]);
const world = createWorld(createWorldSettings());
updateWorld(world, undefined, 1 / 60);
