// Test de l'identification de signaux du Scanner (web/index.html, bloc ID). Lancer : node firmware/tests/idmode_test.js
const fs = require('fs'), path = require('path');
const html = fs.readFileSync(path.join(__dirname, '../../web/index.html'), 'utf8');
const m = html.match(/\/\/ ID-BEGIN[^\n]*\n([\s\S]*?)\/\/ ID-END/);
if (!m) throw new Error('bloc ID introuvable');
const { idParse, idRegions, idNext, idStore, idVisible } = new Function(m[1] + '; return { idParse, idRegions, idNext, idStore, idVisible };')();
let fails = 0;
const check = (what, ok) => { if (!ok) fails++; console.log((ok ? 'ok    ' : 'ECHEC ') + what); };

const r = idParse('ID,5769,DJI,5,5,-56');
check('réponse lue', r.freq === 5769 && r.kind === 'DJI' && r.votes === 5 && r.dbm === -56);
check('refus pendant le chrono', idParse('ID,5769,BUSY').error === 'BUSY');
check('ligne sans rapport ignorée', idParse('ACK:C5=OFF') === null);

// Balayage de 5645 à 5917 : bruit à 120, un analogique pointu vers 5695, un numérique large de 5750 à 5790
const pts = [];
for (let f = 5645; f <= 5917; f += 2) {
  let v = 120;
  if (Math.abs(f - 5695) <= 6) v = 600 - Math.abs(f - 5695) * 30;
  if (f >= 5750 && f <= 5790) v = 500 + (f % 3) * 5;
  pts.push({ freq: f, v });
}
const g = idRegions(pts, 300);
check('deux signaux au-dessus du seuil', g.length === 2);
check('signal étroit : mesuré sur sa pointe', Math.abs(g[0].center - 5695) <= 1);
check('signal large : mesuré au milieu', Math.abs(g[1].center - 5770) <= 3);
check('seuil au-dessus de tout → rien', idRegions(pts, 900).length === 0);

const labels = [{ freq: 5695, kind: 'ANALOG' }, { freq: 5770, kind: 'DJI' }];
check('signal passé sous le seuil → étiquette effacée', idVisible(labels, [g[1]]).map(x => x.kind).join() === 'DJI');
check('seuil au-dessus de tout → plus aucune étiquette', idVisible(labels, idRegions(pts, 900)).length === 0);

let n = idNext(g, [], 1000);
check('le plus fort d’abord', n && n.region === g[0]);
let res = idStore([], { freq: n.freq, kind: 'ANALOG' }, n.region, 1000);
n = idNext(g, res, 2000);
check('puis celui pas encore mesuré', n && n.region === g[1]);
res = idStore(res, { freq: n.freq, kind: 'DJI' }, n.region, 2000);
check('tout est connu → on attend', idNext(g, res, 3000) === null);
n = idNext(g, res, 30000);
check('puis on revérifie le plus ancien', n && n.region === g[0]);

res = idStore(res, { freq: g[1].center, kind: 'OTHER' }, g[1], 30000);
check('en auto, une mesure ratée ne change pas l’étiquette', res.find(x => x.freq === g[1].center).kind === 'DJI');
res = idStore(res, { freq: g[1].center, kind: 'OTHER' }, g[1], 31000);
res = idStore(res, { freq: g[1].center, kind: 'OTHER' }, g[1], 32000);
check('mais trois de suite, si', res.find(x => x.freq === g[1].center).kind === 'OTHER');
n = idNext([g[1]], res, 40000);
check('pas reconnu au milieu → on essaie la pointe', n.freq === g[1].peak);
res = idStore(res, { freq: 5695, kind: 'NONE' }, null, 41000);
check('en manuel, la réponse remplace toujours', res.find(x => x.freq === 5695).kind === 'NONE');

console.log(fails ? `\nidmode_test ECHEC (${fails})` : '\nidmode_test OK');
process.exit(fails ? 1 : 0);
