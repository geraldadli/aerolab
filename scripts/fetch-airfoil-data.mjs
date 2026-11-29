import { createHash, randomUUID } from 'node:crypto';
import { mkdir, readFile, rename, rm, writeFile } from 'node:fs/promises';
import { dirname, join } from 'node:path';
import { fileURLToPath } from 'node:url';

const manifest = JSON.parse(await readFile(new URL('./airfoil-data-manifest.json', import.meta.url), 'utf8'));
const root = fileURLToPath(new URL('../dist/airfoil-data/v1/', import.meta.url));
const matches = (bytes, file) => bytes.length === file.bytes &&
  createHash('sha256').update(bytes).digest('hex') === file.sha256;

async function prepare(file) {
  const parts = file.path.split('/');
  if (!parts.every(part => /^[\w-][\w.-]*$/.test(part))) throw new Error(`Invalid asset path: ${file.path}`);
  const target = join(root, ...parts);
  const local = await readFile(target).catch(error => {
    if (error.code !== 'ENOENT') throw error;
    return null;
  });
  if (local && matches(local, file)) return null;

  const response = await fetch(new URL(file.path, manifest.base), {
    redirect: 'error',
    signal: AbortSignal.timeout(45000),
  });
  if (!response.ok) throw new Error(`${file.path}: HTTP ${response.status}`);
  const bytes = Buffer.from(await response.arrayBuffer());
  if (!matches(bytes, file)) throw new Error(`${file.path}: size or SHA-256 mismatch`);
  return { target, bytes };
}

try {
  if (manifest.version !== 1) throw new Error('Unsupported airfoil data manifest');
  // Verify all newly downloaded data before replacing any files.
  const pending = (await Promise.all(manifest.files.map(prepare))).filter(Boolean);
  for (const { target, bytes } of pending) {
    await mkdir(dirname(target), { recursive: true });
    const temporary = `${target}.${randomUUID()}.tmp`;
    try {
      await writeFile(temporary, bytes, { flag: 'wx' });
      await rename(temporary, target);
    } finally {
      await rm(temporary, { force: true });
    }
  }
  console.log(`Verified ${manifest.files.length} airfoil data and source files (${pending.length} downloaded).`);
} catch (error) {
  console.error('Airfoil data setup failed. ' + error.message);
  process.exitCode = 1;
}
