import {optimizeTrainer,testConditions} from './flight-designs.js';
let catalog;
self.onmessage=({data})=>{
  if(data.type==='init'){catalog=data.catalog;return;}
  const {id,type,conditions,selectedId}=data;
  try{
    if(!catalog)throw new Error('Design library is not ready.');
    const result=type==='optimize'?optimizeTrainer(catalog,conditions,(done,total)=>self.postMessage({id,progress:{done,total}})):
      testConditions(catalog,selectedId,conditions);
    self.postMessage({id,type,result});
  }catch(error){self.postMessage({id,type,error:error.message});}
};
