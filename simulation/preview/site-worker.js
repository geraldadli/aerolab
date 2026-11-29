import {createFlightSite,assessFlightSite} from '../runtime/flight-site.js';
let run;
self.onmessage=({data})=>{
  if(data.type==='initialize'){run=data.run;return;}
  try{
    if(!run)throw new Error('Replay not loaded.');
    const assessment=assessFlightSite(run.envelope,createFlightSite(data.settings),run.trace,{sourceRunOk:run.ok});
    self.postMessage({id:data.id,assessment});
  }catch(error){self.postMessage({id:data.id,error:error.message});}
};
