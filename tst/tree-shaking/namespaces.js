import { box, rigidBody } from '../../dist/index.js';

console.log(box.create({ halfExtents: [1, 1, 1] }), rigidBody.getVelocityAtPoint);
