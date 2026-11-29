import assert from 'node:assert/strict';
import {spawnSync} from 'node:child_process';
import {createHash} from 'node:crypto';
import {cpSync,mkdtempSync,readFileSync,realpathSync,rmSync,writeFileSync} from 'node:fs';
import {tmpdir} from 'node:os';
import path from 'node:path';
import {fileURLToPath} from 'node:url';

export const repo = fileURLToPath(new URL('../',import.meta.url));
export const rankingPath = 'docs/trainer-climb-limit-ranking.json';
export const basePatches = ['trainer-span-search.runtime.patch','trainer-climb-limit.runtime.patch'];
export const read = file => JSON.parse(readFileSync(file,'utf8'));
export const hash = data => createHash('sha256').update(data).digest('hex');
export const fileHash = file => hash(readFileSync(file));

export function trainerResearchInputs(directory) {
  const ranking = read(path.join(repo,rankingPath));
  assert.equal(ranking.winner,'s215-c875');
  assert.equal(ranking.climbController,'trainer-climb-limit-2');
  const winner = ranking.candidates.find(row=>row.id===ranking.winner);
  const files = ['high.json','low.json'].map(name=>path.resolve(directory,winner.id,name));
  assert.deepEqual(files.map(fileHash),winner.coefficientsSha256);
  for (const [source,expected] of Object.entries(ranking.sourceSha256)) {
    assert.equal(fileHash(path.join(repo,source)),expected,'Stale trainer reference: '+source);
  }
  return {ranking,winner,files};
}

export async function withTrainerRuntime(prefix,patches,callback) {
  const tempRoot = realpathSync(tmpdir());
  const directory = mkdtempSync(path.join(tempRoot,prefix));
  try {
    const runtime = path.join(directory,'runtime');
    cpSync(path.join(repo,'simulation/runtime'),runtime,{recursive:true});
    cpSync(path.join(repo,'simulation/climb-limit-integration.mjs'),path.join(runtime,'climb-limit-integration.mjs'));
    writeFileSync(path.join(directory,'package.json'),'{"type":"module"}\n');
    for (const patchFile of patches) {
      const result = spawnSync('git',['apply','--whitespace=error',path.join(repo,'simulation',patchFile)],
        {cwd:directory,encoding:'utf8'});
      assert.equal(result.status,0,result.error?.message ?? result.stderr);
    }
    return await callback(runtime);
  } finally {
    assert.equal(path.dirname(realpathSync(directory)),tempRoot);
    rmSync(directory,{recursive:true,force:true});
  }
}
