import http from 'node:http';
import {readFile} from 'node:fs/promises';
import path from 'node:path';
import {fileURLToPath} from 'node:url';
const root=fileURLToPath(new URL('../simulation/',import.meta.url));
const types={'.html':'text/html','.js':'text/javascript','.json':'application/json'};
http.createServer(async(req,res)=>{
  try{
    const pathname=decodeURIComponent(new URL(req.url,'http://localhost').pathname),relative=pathname==='/'?'preview/index.html':pathname.slice(1);
    if(!/^(preview|runtime)\//.test(relative))throw new Error('Not found');
    const file=path.resolve(root,relative),within=path.relative(root,file);
    if(within.startsWith('..')||path.isAbsolute(within)||!types[path.extname(file)])throw new Error('Not found');
    const data=await readFile(file);res.writeHead(200,{'Content-Type':types[path.extname(file)],'Cache-Control':'no-store'});res.end(data);
  }catch{res.writeHead(404);res.end('Not found');}
}).listen(4183,'127.0.0.1',()=>console.log('Calm climb development replay: http://127.0.0.1:4183'));
