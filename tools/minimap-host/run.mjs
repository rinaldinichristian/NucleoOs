// Host test runner for the native Wi-Fi Minimap app (npm run minimap:test).
// Compiles the REAL firmware sources minimap_core.c + presence_detect.c on the host PC
// with zero ESP-IDF dependency and verifies SCAN mode, LIVE mode, and binary persistence.
import { execFileSync } from 'node:child_process';
import { mkdirSync } from 'node:fs';
import { dirname, join } from 'node:path';
import { fileURLToPath } from 'node:url';

const here = dirname(fileURLToPath(import.meta.url));
const root = join(here, '..', '..');
const appDir = join(root, 'firmware', 'components', 'nucleo_app');
const outDir = join(root, 'build', 'minimap-host');
mkdirSync(outDir, { recursive: true });

const exe = join(outDir, process.platform === 'win32' ? 'minimap_test.exe' : 'minimap_test');
const cc = process.env.CC || 'cc';

execFileSync(cc, [
  '-std=c11', '-O2', '-Wall', '-Wextra', '-Werror',
  `-I${appDir}`,
  join(appDir, 'presence_detect.c'),
  join(appDir, 'minimap_core.c'),
  join(here, 'test_minimap.c'),
  '-lm',
  '-o', exe,
], { stdio: 'inherit' });

execFileSync(exe, [], { stdio: 'inherit' });
