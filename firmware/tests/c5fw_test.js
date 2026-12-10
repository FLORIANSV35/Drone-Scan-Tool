// Test de la mise à jour du C5 depuis l'appli (web/index.html, bloc FW), contre un faux S3
// qui perd des lignes. Lancer : node firmware/tests/c5fw_test.js
const fs = require('fs'), path = require('path'), crypto = require('crypto');
const html = fs.readFileSync(path.join(__dirname, '../../web/index.html'), 'utf8');
const m = html.match(/\/\/ FW-BEGIN[^\n]*\n([\s\S]*?)\/\/ FW-END/);
if (!m) throw new Error('bloc FW introuvable');
const { fwImageInfo, fwDataLine, fwParse, fwTransfer, fwQueue } =
  new Function(m[1] + '; return { fwImageInfo, fwDataLine, fwParse, fwTransfer, fwQueue };')();
let fails = 0;
const check = (what, ok) => { if (!ok) fails++; console.log((ok ? 'ok    ' : 'ECHEC ') + what); };

// Un début d'image ESP32-C5 comme en produit la compilation.
const header = new Uint8Array(160);
header[0] = 0xE9; header[12] = 23;
header.set([0x32, 0x54, 0xCD, 0xAB], 32);
header.set(Buffer.from('1.2.6+c5zero'), 48);
header.set(Buffer.from('08:22:10'), 112);
header.set(Buffer.from('Dec 10 2026'), 128);
const info = fwImageInfo(header);
check('version et date lues dans l’image', info && info.version === '1.2.6+c5zero' && info.date === 'Dec 10 2026');
const s3Image = Uint8Array.from(header); s3Image[12] = 9;
check('une image pour une autre puce est refusée', fwImageInfo(s3Image) === null);
check('un fichier quelconque est refusé', fwImageInfo(new Uint8Array(500)) === null);
check('une ligne tient dans une commande du S3', fwDataLine(new Uint8Array(2000000), 1966000).length < 239);
check('erreur lue', fwParse('FW,ERR,BOARD').error === 'BOARD' && fwParse('ID,1') === null);

// Faux S3 : comme C5Update.cpp.
function fakeS3(queue, { lose = 0, board = true } = {}) {
  let image, got, sha, seed = 5;
  const random = () => (seed = (seed * 48271) % 2147483647) / 2147483647;
  const say = l => { if (!(l.startsWith('FW,ACK') && random() < lose)) queue.push(fwParse(l)); };
  const state = { received: null, lines: 0 };
  state.send = async text => {
    for (const line of text.split('\n').filter(Boolean)) {
      state.lines++;
      if (line.startsWith('C5FW:D:') && random() < lose) continue;
      if (line.startsWith('C5FW:BEGIN:')) {
        const [size, h] = line.slice(11).split(',');
        image = Buffer.alloc(+size); got = 0; sha = h; say('FW,READY');
      } else if (line.startsWith('C5FW:D:')) {
        const [at, b64] = line.slice(7).split(',');
        if (+at === got) got += Buffer.from(b64, 'base64').copy(image, got);
        say(`FW,ACK,${got}`);
      } else if (line === 'C5FW:END') {
        if (got !== image.length || crypto.createHash('sha256').update(image).digest('hex') !== sha) say('FW,ERR,CHECKSUM');
        else if (!board) say('FW,ERR,BOARD');
        else { state.received = image; say('FW,FLASH,50'); say('FW,DONE,1.2.6+c5zero'); }
      }
    }
  };
  return state;
}

(async () => {
  const bytes = new Uint8Array(crypto.randomBytes(40007));
  const sha = crypto.createHash('sha256').update(bytes).digest('hex');
  for (const lose of [0, 0.02]) {
    const q = fwQueue(), s3 = fakeS3(q, { lose }), said = [];
    let clock = 0;
    const version = await fwTransfer(bytes, sha, s3.send, ms => q.next(Math.min(ms, 5)), t => said.push(t), () => (clock += 10));
    check(`envoi complet avec ${lose * 100} % de pertes (${s3.lines} lignes)`, version === '1.2.6+c5zero' && s3.received && Buffer.compare(s3.received, Buffer.from(bytes)) === 0);
    check('avancement affiché jusqu’à 100 %', said.some(t => t.includes('100 %')) && said.some(t => t.startsWith('Écriture')));
  }
  const q = fwQueue(), s3 = fakeS3(q, { board: false });
  const refused = await fwTransfer(bytes, sha, s3.send, ms => q.next(Math.min(ms, 5)), () => {}).then(() => '', e => e.message);
  check('mauvaise carte : message clair', refused.includes('pas fait pour ce modèle'));
  const silent = await fwTransfer(bytes, sha, async () => {}, async () => null, () => {}).then(() => '', e => e.message);
  check('timer muet (ancien firmware) : message clair', silent.includes('ne répond pas'));
  console.log(fails ? `${fails} échec(s)` : 'tout est bon');
  process.exit(fails ? 1 : 0);
})();
