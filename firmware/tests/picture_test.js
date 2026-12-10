// Test de la lecture des photos dans l'appli (web/index.html, bloc PIC). Lancer : node firmware/tests/picture_test.js
const fs = require('fs'), path = require('path');
const html = fs.readFileSync(path.join(__dirname, '../../web/index.html'), 'utf8');
const m = html.match(/\/\/ PIC-BEGIN[^\n]*\n([\s\S]*?)\/\/ PIC-END/);
if (!m) throw new Error('bloc PIC introuvable');
const { picParse } = new Function(m[1] + '; return { picParse };')();
let fails = 0;
const check = (what, ok) => { if (!ok) fails++; console.log((ok ? 'ok    ' : 'ECHEC ') + what); };

const b = picParse('PIC,5658,B,240,180');
check('début', b.type === 'begin' && b.freq === 5658 && b.w === 240 && b.h === 180);

// Comme le C5 : un caractère par pixel, « 0 » + gris/4.
const greys = [0, 4, 40, 128, 200, 252, 255];
const chars = greys.map(g => String.fromCharCode(48 + (g >> 2))).join('');
const r = picParse(`PIC,5658,R,17,${chars}`);
check('rangée', r.type === 'row' && r.row === 17 && r.pixels.length === greys.length);
check('gris retrouvés à 4 près', r.pixels.every((v, i) => Math.abs(v - greys[i]) <= 4));
check('noir et blanc exacts', r.pixels[0] === 0 && r.pixels[6] === 255);

// Les 64 caractères possibles ne contiennent ni virgule ni étoile (séparateurs des protocoles).
const all = Array.from({ length: 64 }, (_, i) => String.fromCharCode(48 + i)).join('');
check('aucun séparateur dans les pixels', !all.includes(',') && !all.includes('*'));
check('les 64 niveaux lus', picParse(`PIC,5658,R,0,${all}`).pixels.length === 64);

check('fin', picParse('PIC,5658,E').type === 'end');
check('pas d’analogique', picParse('PIC,5658,NONE').error === 'NONE');
check('refus pendant le chrono', picParse('PIC,5658,BUSY').error === 'BUSY');
check('erreur inconnue', picParse('PIC,5658,BOF').error === 'ERR');
check('ligne sans rapport ignorée', picParse('ID,5658,ANALOG,5,5,-40') === null);
check('taille absurde ignorée', picParse('PIC,5658,B,9999,5') === null);

console.log(fails ? `${fails} échec(s)` : 'tout est bon');
process.exit(fails ? 1 : 0);
