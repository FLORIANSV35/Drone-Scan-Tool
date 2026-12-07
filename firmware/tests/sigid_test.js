// Test du classement de signaux du scanner (web/index.html, bloc SIGID). Lancer : node firmware/tests/sigid_test.js
const fs = require('fs'), path = require('path');
const html = fs.readFileSync(path.join(__dirname, '../../web/index.html'), 'utf8');
const m = html.match(/\/\/ SIGID-BEGIN([\s\S]*?)\/\/ SIGID-END/);
if (!m) throw new Error('bloc SIGID introuvable');
const { sigIdAnalyze, SIGID_RULES } = new Function(m[1] + '; return { sigIdAnalyze, SIGID_RULES };')();

let seed = 7; const rnd = () => (seed = (seed * 16807) % 2147483647) / 2147483647;
// Profil synthétique (dB au-dessus du bruit) : points (écart au centre MHz → baisse dB), interpolation linéaire.
function shape(pts, dev) {
  const d = Math.abs(dev);
  for (let i = 1; i < pts.length; i++) if (d <= pts[i][0]) return pts[i - 1][1] + (pts[i][1] - pts[i - 1][1]) * (d - pts[i - 1][0]) / (pts[i][0] - pts[i - 1][0]);
  return pts[pts.length - 1][1];
}
const SHAPES = {   // [écart MHz, baisse dB] : demi-largeurs à -3, -10, -20 dB
  analog: [[0, 0], [4, -3], [8, -10], [12, -20], [20, -35], [60, -50]],
  dji20:  [[0, 0], [9, -3], [10.5, -10], [12.5, -20], [20, -35], [60, -50]],
  hdzero: [[0, 0], [12.5, -3], [14.5, -10], [17, -20], [25, -35], [60, -50]],
  dji40:  [[0, 0], [18, -3], [21, -10], [25, -20], [35, -35], [60, -50]],
};
function profile(kind, center, strengthDb, step) {
  const pts = [];
  for (let f = 5645; f <= 5917; f += step) {
    const sig = strengthDb + shape(SHAPES[kind], f - center);
    const noise = 0;                                    // bruit à 0 dB
    const lin = Math.pow(10, sig / 10) + Math.pow(10, noise / 10);
    pts.push({ freq: f, v: Math.round((116 + 10 * Math.log10(lin) * 16) + (rnd() - 0.5) * 6) });
  }
  return pts;
}
let fail = 0;
function check(name, got, want) { const ok = got === want; if (!ok) fail++; console.log((ok ? 'ok   ' : 'ECHEC') + ' ' + name + ' → ' + got + (ok ? '' : ' (attendu ' + want + ')')); }
for (const step of [1, 2]) {
  for (const [kind, key] of [['analog', 'analog'], ['dji20', 'dji20'], ['hdzero', 'hdzero'], ['dji40', 'dji40']]) {
    const r = sigIdAnalyze(profile(kind, 5800, 35, step));
    check(`${kind} @${step} MHz : un seul pic`, r.peaks.length, 1);
    if (r.peaks.length) {
      const p = r.peaks[0];
      check(`${kind} @${step} MHz : type`, p.type.key, key);
      console.log(`       freq ${p.freq} w3 ${p.w3.toFixed(1)} w10 ${p.w10.toFixed(1)} w20 ${p.w20.toFixed(1)} plat ${p.flat.toFixed(2)}`);
    }
  }
}
check('pas de pic sur du bruit seul', sigIdAnalyze(profile('analog', 5800, -30, 1)).peaks.length, 0);
check('trop grossier à 5 MHz', !!sigIdAnalyze(profile('analog', 5800, 35, 5)).tooCoarse, true);
const two = (() => { const a = profile('analog', 5740, 35, 1), b = profile('dji20', 5860, 33, 1); return a.map((p, i) => ({ freq: p.freq, v: Math.max(p.v, b[i].v) })); })();
const r2 = sigIdAnalyze(two);
check('deux signaux séparés : 2 pics', r2.peaks.length, 2);
check('  1er = analogique', r2.peaks[0] && r2.peaks[0].type.key, 'analog');
check('  2e = DJI 20', r2.peaks[1] && r2.peaks[1].type.key, 'dji20');
check('signal faible (12 dB) : trop faible', sigIdAnalyze(profile('hdzero', 5800, 14, 1)).peaks.map(p => p.type.key).join(',') || 'aucun', 'weak');
check('signal au bord de plage', sigIdAnalyze(profile('analog', 5917, 35, 1)).peaks[0].type.key, 'edge');
console.log(fail ? `\n${fail} ECHEC(S)` : '\nsigid_test OK');
process.exit(fail ? 1 : 0);
