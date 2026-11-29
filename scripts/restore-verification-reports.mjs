import { createReadStream, createWriteStream } from 'node:fs';
import { access, link, rm } from 'node:fs/promises';
import { randomUUID } from 'node:crypto';
import { pipeline } from 'node:stream/promises';
import { createGunzip } from 'node:zlib';

const reports = ['disturbance', 'combined-recovery', 'crosswind'];
for (const report of reports) {
  const relative = `../docs/flight-${report}-verification.json`;
  const target = new URL(relative, import.meta.url);
  const exists = await access(target).then(() => true, error => {
    if (error.code !== 'ENOENT') throw error;
    return false;
  });
  if (exists) continue;
  const temporary = new URL(`${relative}.${randomUUID()}.tmp`, import.meta.url);
  try {
    await pipeline(createReadStream(new URL(relative + '.gz', import.meta.url)), createGunzip(),
      createWriteStream(temporary, { flags: 'wx' }));
    // Link the complete file without replacing a separately generated report.
    await link(temporary, target).catch(error => {
      if (error.code !== 'EEXIST') throw error;
    });
    console.log(`Restored ${target.pathname.split('/').at(-1)}.`);
  } finally {
    await rm(temporary, { force: true });
  }
}
