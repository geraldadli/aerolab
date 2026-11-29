// Publish only the flight feature and navigation; retain all existing remote assets.
const fs=require('node:fs'),path=require('node:path'),zlib=require('node:zlib'),crypto=require('node:crypto');
const base=path.resolve(__dirname,'..');
const cliArg=process.argv.indexOf('--firebase-tools');
const cli=cliArg>=0?path.resolve(process.argv[cliArg+1],'lib'):path.dirname(require.resolve('firebase-tools/lib/auth.js'));
const auth=require(path.join(cli,'auth.js'));
const {requireAuth}=require(path.join(cli,'requireAuth.js'));
const {Client}=require(path.join(cli,'apiv2.js'));
const project='virtual-aerospace-lab-f22bb';
const names=['flight-designs.js','flight-design-worker.js','aircraft-data/trainer-designs-v1.json','aircraft-data/generate_designs.py','flight-3d.js','flight.html','flight.css','flight.js','flight-physics.js','aircraft-data/trainer-v1.json','aircraft-data/aircraft_model.py','aircraft-data/generate_aircraft.py','index.html','airfoils.html','console.css','app.js','airfoils.js','sw.js'];
names.push('physics.js','airfoil-data.js','airfoil-experiments.js','wing-comparison.css');
names.push('flight-design-lab.html',...[
 'flight-view.css','flight-view.js','scene.js','preview/replay-model.js','runtime/rigid-body.js','calm.json','from-left.json','from-right.json',
].map(file=>'trainer-view/'+file));
async function main(){
 const account=auth.getProjectDefaultAccount(base);
 if(!account)throw new Error('Firebase CLI has no signed-in account.');
 const options={project,...account};await requireAuth(options);
 const api=new Client({urlPrefix:'https://firebasehosting.googleapis.com',apiVersion:'v1beta1',auth:true});
 const old=(await api.get(`/sites/${project}/releases`,{queryParams:{pageSize:1}})).body.releases[0];
 const oldName=old.version.name;
 const oldVersion=(await api.get('/'+oldName)).body;
 const files={};let pageToken='';
 do{const result=(await api.get('/'+oldName+'/files',{queryParams:{status:'ACTIVE',pageSize:1000,...(pageToken?{pageToken}:{})}})).body;
 for(const file of result.files||[])files[file.path]=file.hash;
 pageToken=result.nextPageToken||'';}while(pageToken);
 const cloudPaths=Object.keys(files).filter(p=>p.startsWith('/airfoil-data/'));
 if(!cloudPaths.includes('/airfoil-data/v1/airfoils.json')||!cloudPaths.includes('/airfoil-data/v1/experimental.json'))throw new Error('Existing cloud airfoil dataset is missing from the manifest.');
 const original={...files};const blobs={};
 for(const name of names){const blob=zlib.gzipSync(fs.readFileSync(path.join(base,'dist',name)));const hash=crypto.createHash('sha256').update(blob).digest('hex');files['/'+name]=hash;blobs[hash]=blob;}
 const changed=names.filter(n=>original['/'+n]!==files['/'+n]);
 console.log(JSON.stringify({previousVersion:oldName,existingFileCount:Object.keys(original).length,preservedAirfoilFiles:cloudPaths.length,changedPaths:changed},null,2));
 if(!process.argv.includes('--publish'))return;
 const config=oldVersion.config||{};
 config.headers=config.headers||[];
 if(!config.headers.some(h=>h.glob==='/aircraft-data/*.py'))config.headers.push({glob:'/aircraft-data/*.py',headers:{'Content-Type':'text/plain; charset=utf-8','X-Content-Type-Options':'nosniff'}});
 const version=(await api.post(`/sites/${project}/versions`,{config})).body.name;
 const populate=(await api.post('/'+version+':populateFiles',{files})).body;
 for(const hash of populate.uploadRequiredHashes||[]){
  if(!blobs[hash])throw new Error('A preserved cloud file unexpectedly requires uploading; release stopped.');
  const url=new URL(populate.uploadUrl+'/'+hash);
  if(url.hostname!=='upload-firebasehosting.googleapis.com'||!url.pathname.startsWith(`/upload/sites/${project}/versions/`))throw new Error('Unexpected upload destination.');
  const uploader=new Client({urlPrefix:url.origin,auth:true});
  await uploader.post(url.pathname,blobs[hash],{headers:{'Content-Type':'application/octet-stream'}});
 }
 for(const p of cloudPaths)if(files[p]!==original[p])throw new Error('Preserved data hash changed.');
 await api.patch('/'+version,{status:'FINALIZED'},{queryParams:{updateMask:'status'}});
 // Avoid overwriting a release published by another task while this build was uploading.
 const latest=(await api.get(`/sites/${project}/releases`,{queryParams:{pageSize:1}})).body.releases[0];
 if(latest.version.name!==oldName)throw new Error('The live release changed during upload. Re-run to merge against the new release.');
 const release=(await api.post(`/sites/${project}/releases`,{message:'Add the verified 3D trainer takeoff replay and retain the design and weather lab'},{queryParams:{versionName:version}})).body;
 fs.writeFileSync(path.join(__dirname,'flight-hosting-release.json'),JSON.stringify({previousVersion:oldName,release,cloudPaths,changed},null,2));
 console.log('DEPLOYED https://'+project+'.web.app/flight.html');
 console.log('Cloud airfoil files retained unchanged: '+cloudPaths.length);
}
main().catch(error=>{console.error('Hosting operation failed: '+(error.message||'Unknown error'));process.exitCode=1;});
