import {trajectoryPosition} from '../src/motion.mjs';
let text='';for await (const chunk of process.stdin) text+=chunk;
const input=JSON.parse(text);
process.stdout.write(JSON.stringify(input.times.map(time=>trajectoryPosition(input.trajectory,time))));
