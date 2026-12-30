// ============================================================
// Simulacija komunikacije vidljivom svjetloscu (VLC)
// izmedu dva ESP32 uredaja preko UART-a (8N1)
// Seminar RUS, tema 12.1 - Nikola Grijak
//
// Pokretanje:  node vlc_sim.js
// Izlaz:       VLC_rezultati_Grijak.csv  i  grafovi.html
// ============================================================

const fs = require("fs");

// ---------------- PARAMETRI SIMULACIJE ----------------------
const IME = "Grijak";
const UDALJENOSTI_CM = [1, 2, 3, 5, 7, 10, 12, 15];
const BRZINE_BAUD = [300, 1200, 2400, 4800, 9600];
const OSVJETLJENJA = {
  // A = srednja razina ambijentalnog svjetla [V]
  // F = amplituda treperenja na 100 Hz [V] (mrezna rasvjeta 2 x 50 Hz)
  tamno:        { A: 0.000, F: 0.000 },
  dnevno:       { A: 0.030, F: 0.000 },
  fluorescentno:{ A: 0.030, F: 0.015 },
};

const BROJ_PAKETA = 200;     // paketa po jednoj tocki mjerenja
const UZORAKA_PO_BITU = 16;  // vremenska rezolucija simulacije

// Model prijemnika (fotodioda + LM393 komparator)
const S1 = 8.0;        // napon signala na 1 cm [V*cm^2]  ->  S(d) = S1 / d^2
const V_MAX = 1.0;     // zasicenje prijemnika [V]
const V_PRAG = 0.06;   // prag komparatora (potenciometar) [V]
const SIGMA = 0.008;   // standardna devijacija suma [V]
const TAU = 15e-6;     // vremenska konstanta prijemnika RC [s]

// ---------------- POMOCNE FUNKCIJE ---------------------------
// Generator slucajnih brojeva sa sjemenom (ponovljivi rezultati)
function mulberry32(seed) {
  return function () {
    seed |= 0; seed = (seed + 0x6d2b79f5) | 0;
    let t = Math.imul(seed ^ (seed >>> 15), 1 | seed);
    t = (t + Math.imul(t ^ (t >>> 7), 61 | t)) ^ t;
    return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
  };
}
let rnd = mulberry32(2026);

// Gaussov sum (Box-Muller)
function gauss() {
  const u = 1 - rnd(), v = rnd();
  return Math.sqrt(-2 * Math.log(u)) * Math.cos(2 * Math.PI * v);
}

// CRC-8 (polinom 0x07)
function crc8(bytes) {
  let c = 0;
  for (const b of bytes) {
    c ^= b;
    for (let i = 0; i < 8; i++) c = c & 0x80 ? ((c << 1) ^ 0x07) & 0xff : (c << 1) & 0xff;
  }
  return c;
}

// Paket: [0xAA][redni broj][12 B podataka][CRC8]  = 15 B
function napraviPaket(seq) {
  const podaci = Array.from("GRIJAK-VLC12").map((ch) => ch.charCodeAt(0));
  const tijelo = [seq & 0xff, ...podaci];
  return [0xaa, ...tijelo, crc8(tijelo)];
}

// Bajt -> UART 8N1 bitovi: start(0), 8 bitova LSB prvi, stop(1)
function uartBitovi(bajt) {
  const b = [0];
  for (let i = 0; i < 8; i++) b.push((bajt >> i) & 1);
  b.push(1);
  return b;
}

// ---------------- JEDNA TOCKA MJERENJA ------------------------
function simuliraj(d, baud, osv) {
  const Tb = 1 / baud;
  const dt = Tb / UZORAKA_PO_BITU;
  const alfa = dt / (TAU + dt);              // RC niskopropusni filtar
  const S = Math.min(S1 / (d * d), V_MAX);   // jacina signala na udaljenosti d

  // 1) Predajnik: niz bitova (LED upaljena = 1, mirovanje UART-a = 1)
  const bitovi = [];
  const paketi = [];
  for (let p = 0; p < BROJ_PAKETA; p++) {
    const pk = napraviPaket(p);
    paketi.push(pk);
    bitovi.push(1, 1, 1);                    // pauza izmedu paketa
    for (const bajt of pk) bitovi.push(...uartBitovi(bajt));
  }
  bitovi.push(1, 1, 1);

  // 2) Kanal + prijemnik: digitalni izlaz komparatora po uzorcima
  const izlaz = new Uint8Array(bitovi.length * UZORAKA_PO_BITU);
  let v = osv.A;  // napon na fotodiodi nakon RC filtra
  let k = 0;
  let pogresniBitovi = 0;
  for (let i = 0; i < bitovi.length; i++) {
    for (let s = 0; s < UZORAKA_PO_BITU; s++, k++) {
      const t = k * dt;
      const ambijent = osv.A + osv.F * Math.sin(2 * Math.PI * 100 * t);
      const ulaz = bitovi[i] * S + ambijent;
      v += alfa * (ulaz - v);
      const vSum = v + SIGMA * gauss();
      izlaz[k] = vSum > V_PRAG ? 1 : 0;
      // BER fizickog sloja: odluka u sredini bita uz idealnu sinkronizaciju
      if (s === UZORAKA_PO_BITU / 2 && izlaz[k] !== bitovi[i]) pogresniBitovi++;
    }
  }

  // 3) UART prijemnik (kao hardverski UART u ESP32)
  const primljeno = [];
  let i = 1;
  while (i < izlaz.length - 10 * UZORAKA_PO_BITU) {
    if (izlaz[i - 1] === 1 && izlaz[i] === 0) {            // padajuci brid = start bit
      const sred = i + UZORAKA_PO_BITU / 2;
      if (izlaz[sred] !== 0) { i++; continue; }            // lazni start
      let bajt = 0;
      for (let b = 0; b < 8; b++) {
        bajt |= izlaz[sred + (b + 1) * UZORAKA_PO_BITU] << b;
      }
      const stop = izlaz[sred + 9 * UZORAKA_PO_BITU];
      if (stop === 1) primljeno.push(bajt);                // greska okvira -> odbaci
      i = sred + 9 * UZORAKA_PO_BITU;
    } else i++;
  }

  // 4) Brojanje ispravnih paketa (sinkronizacija na 0xAA + provjera CRC-a)
  const ispravni = new Set();
  for (let j = 0; j + 14 < primljeno.length; j++) {
    if (primljeno[j] !== 0xaa) continue;
    const tijelo = primljeno.slice(j + 1, j + 14);
    if (crc8(tijelo) === primljeno[j + 14]) {
      ispravni.add(tijelo[0]);
      j += 14;
    }
  }

  return {
    ber: pogresniBitovi / bitovi.length,
    gubitak: 1 - ispravni.size / BROJ_PAKETA,
    poslanoBitova: bitovi.length,
    pogresnihBitova: pogresniBitovi,
    ispravnihPaketa: ispravni.size,
  };
}

// ---------------- GLAVNI PROGRAM -----------------------------
const redovi = [];
console.log("Simulacija u tijeku...");
for (const [nazivOsv, osv] of Object.entries(OSVJETLJENJA)) {
  for (const baud of BRZINE_BAUD) {
    for (const d of UDALJENOSTI_CM) {
      const r = simuliraj(d, baud, osv);
      redovi.push({ osvjetljenje: nazivOsv, baud, d, ...r });
      console.log(
        `${nazivOsv.padEnd(13)} ${String(baud).padStart(5)} baud  ${String(d).padStart(2)} cm  ` +
        `BER=${r.ber.toExponential(2)}  gubitak=${(r.gubitak * 100).toFixed(1)} %`
      );
    }
  }
}

// CSV s imenom u nazivu datoteke (zahtjev iz uputa)
const csvNaziv = `VLC_rezultati_${IME}.csv`;
const csv = [
  "osvjetljenje,brzina_baud,udaljenost_cm,poslano_bitova,pogresnih_bitova,BER,ispravnih_paketa,poslano_paketa,gubitak_paketa",
  ...redovi.map((r) =>
    [r.osvjetljenje, r.baud, r.d, r.poslanoBitova, r.pogresnihBitova, r.ber.toExponential(4),
     r.ispravnihPaketa, BROJ_PAKETA, r.gubitak.toFixed(4)].join(",")
  ),
].join("\n");
fs.writeFileSync(csvNaziv, csv);

// HTML s grafovima (otvori u pregledniku)
const html = `<!DOCTYPE html>
<html lang="hr"><head><meta charset="utf-8"><title>VLC simulacija - ${IME}</title>
<script src="https://cdn.jsdelivr.net/npm/chart.js@4"></script>
<style>body{font-family:sans-serif;max-width:900px;margin:auto}canvas{margin:20px 0 50px}</style>
</head><body>
<h2>VLC simulacija - ${IME}</h2>
<h3>Graf 1: BER u ovisnosti o udaljenosti (tamno)</h3><canvas id="g1"></canvas>
<h3>Graf 2: Gubitak paketa u ovisnosti o udaljenosti (tamno)</h3><canvas id="g2"></canvas>
<h3>Graf 3: Gubitak paketa, utjecaj osvjetljenja (2400 baud)</h3><canvas id="g3"></canvas>
<script>
const R = ${JSON.stringify(redovi)};
const D = ${JSON.stringify(UDALJENOSTI_CM)};
const B = ${JSON.stringify(BRZINE_BAUD)};
const O = ${JSON.stringify(Object.keys(OSVJETLJENJA))};
const boje = ["#1f77b4","#ff7f0e","#2ca02c","#d62728","#9467bd"];
function niz(filter, polje, min) {
  return D.map(d => { const r = R.find(x => filter(x) && x.d === d); const v = r[polje];
    return min !== undefined ? Math.max(v, min) : v; });
}
function graf(id, skupovi, yNaslov, log) {
  new Chart(document.getElementById(id), { type: "line",
    data: { labels: D.map(d => d + " cm"), datasets: skupovi },
    options: { scales: { y: { type: log ? "logarithmic" : "linear", title: { display: true, text: yNaslov },
      ...(log ? {} : { min: 0, max: 100 }) }, x: { title: { display: true, text: "udaljenost" } } } } });
}
graf("g1", B.map((b,i) => ({ label: b + " baud", borderColor: boje[i],
  data: niz(x => x.osvjetljenje === "tamno" && x.baud === b, "ber", 1e-5) })), "BER (min. prikaz 1e-5)", true);
graf("g2", B.map((b,i) => ({ label: b + " baud", borderColor: boje[i],
  data: niz(x => x.osvjetljenje === "tamno" && x.baud === b, "gubitak").map(v => v*100) })), "gubitak paketa [%]");
graf("g3", O.map((o,i) => ({ label: o, borderColor: boje[i],
  data: niz(x => x.osvjetljenje === o && x.baud === 2400, "gubitak").map(v => v*100) })), "gubitak paketa [%]");
</script></body></html>`;
fs.writeFileSync("grafovi.html", html);

console.log(`\nGotovo! Spremljeno: ${csvNaziv} i grafovi.html`);