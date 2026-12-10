// Test de la localisation dans l'appli (web/index.html, bloc LOC). Lancer : node firmware/tests/loc_test.js
const fs = require('fs'), path = require('path');
const html = fs.readFileSync(path.join(__dirname, '../../web/index.html'), 'utf8');
const m = html.match(/\/\/ LOC-BEGIN[^\n]*\n([\s\S]*?)\/\/ LOC-END/);
if (!m) throw new Error('bloc LOC introuvable');
const { locParse, locEstimate } = new Function(m[1] + '; return { locParse, locEstimate };')();
let fails = 0;
const check = (what, ok) => { if (!ok) fails++; console.log((ok ? 'ok    ' : 'ECHEC ') + what); };

const l = locParse('LOC,5658,1A2B,640');
check('niveau d’un slave, en dB', l.type === 'level' && l.freq === 5658 && l.id === '1A2B' && l.db === 40);
check('niveau du principal', locParse('LOC,5658,0,320').id === '0');
check('chrono en cours', locParse('LOC,5658,BUSY').error === 'BUSY');
const s = locParse('SL,1A2B:1:-71,00FF:0:-90');
check('deux slaves', s.slaves.length === 2 && s.slaves[0].c5 === true && s.slaves[1].c5 === false && s.slaves[1].rssi === -90);
check('aucun slave', locParse('SL').slaves.length === 0);
check('identifiant douteux écarté', locParse('SL,<img>:1:-1').slaves.length === 0);
check('ligne sans rapport ignorée', locParse('L,A,START,1') === null && locParse('LOC,abc') === null);

// Trois scanners en triangle (~100 m de côté) et un émetteur à une position connue.
const lat0 = 48.85, lon0 = 2.35, my = 111320, mx = my * Math.cos(lat0 * Math.PI / 180);
const at = (x, y) => ({ lat: lat0 + y / my, lon: lon0 + x / mx });
const metres = (p) => ({ x: (p.lon - lon0) * mx, y: (p.lat - lat0) * my });
const scanners = [[0, 0], [100, 0], [50, 87]];
// power : niveau à 1 m (70 attendu ; un émetteur plus fort ou plus faible ne doit pas tout fausser).
const measure = (tx, noise = [0, 0, 0], power = 70) => scanners.map(([x, y], i) => ({
  ...at(x, y), db: power - 22 * Math.log10(Math.max(3, Math.hypot(tx[0] - x, tx[1] - y))) + noise[i],
}));
const error = (e, tx) => Math.hypot(metres(e.best).x - tx[0], metres(e.best).y - tx[1]);
const zoneAt = (e, tx) => {
  const [[s0, w0], [n0, e0]] = e.bounds, p = at(...tx);
  const i = Math.floor((p.lon - w0) / (e0 - w0) * e.grid), j = Math.floor((n0 - p.lat) / (n0 - s0) * e.grid);
  return e.zone[j * e.grid + i];
};

for (const tx of [[50, 30], [20, 10], [70, 50]]) {
  const e = locEstimate(measure(tx));
  check(`mesures parfaites, émetteur en ${tx} : meilleur point à ${error(e, tx).toFixed(0)} m, zone de ${e.width.toFixed(0)} m`,
        error(e, tx) < 15 && zoneAt(e, tx) === 2 && !e.open);
}
for (const power of [62, 80]) {
  const e = locEstimate(measure([40, 40], [0, 0, 0], power));
  check(`émetteur ${power < 70 ? 'faible' : 'puissant'} (8-10 dB d'écart) : toujours dans la zone (meilleur point à ${error(e, [40, 40]).toFixed(0)} m)`, zoneAt(e, [40, 40]) > 0);
}
// Avec l'imprécision réaliste (quelques dB), le vrai point doit rester dans la zone affichée.
const noisy = locEstimate(measure([40, 40], [4, -3, 1]));
check(`mesures à ±4 dB : toujours dans la zone (largeur ${noisy.width.toFixed(0)} m, meilleur point à ${error(noisy, [40, 40]).toFixed(0)} m)`, zoneAt(noisy, [40, 40]) > 0);
const near = locEstimate(measure([95, 5]));
check(`près du scanner 2 : zone resserrée autour de lui (${near.width.toFixed(0)} m)`, error(near, [95, 5]) < 10 && near.width < noisy.width);
// Très loin : signaux faibles partout, la zone sort de la carte et c'est signalé.
const far = locEstimate(measure([900, 600]));
check(`émetteur très loin : signalé comme tel (largeur ${far.width.toFixed(0)} m)`, far.open);

console.log(fails ? `${fails} échec(s)` : 'tout est bon');
process.exit(fails ? 1 : 0);
