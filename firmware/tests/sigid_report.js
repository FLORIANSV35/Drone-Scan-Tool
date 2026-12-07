// Mesures du classement de signaux sur des captures réelles du scanner (bouton « Exporter » de l'onglet Captures).
// Nomme chaque capture d'après le signal (ex. « analogique 5800 », « hdzero R1 », « dji o3 20MHz »), balayage 1 MHz.
// Usage : node firmware/tests/sigid_report.js captures.json
const fs = require('fs'), path = require('path');
const html = fs.readFileSync(path.join(__dirname, '../../web/index.html'), 'utf8');
const m = html.match(/\/\/ SIGID-BEGIN([\s\S]*?)\/\/ SIGID-END/);
const { sigIdAnalyze } = new Function(m[1] + '; return { sigIdAnalyze };')();
const obj = JSON.parse(fs.readFileSync(process.argv[2], 'utf8'));
(obj.captures || obj).forEach(c => {
  const pts = (c.pts || []).map(p => ({ freq: p.freq, v: p.rssi })).sort((a, b) => a.freq - b.freq);
  const r = sigIdAnalyze(pts);
  console.log(`${c.name} (${pts.length} pts, pas ${r.step} MHz)${r.tooCoarse ? ' : pas trop grossier' : ''}`);
  (r.peaks || []).forEach(p => console.log(`   ${p.freq} MHz  +${p.levelDb.toFixed(0)} dB  w3 ${p.w3.toFixed(1)}  w6 ${p.w6.toFixed(1)}  w10 ${p.w10.toFixed(1)}  w20 ${p.w20.toFixed(1)}  plat ${p.flat.toFixed(2)}  → ${p.type.label}`));
});
