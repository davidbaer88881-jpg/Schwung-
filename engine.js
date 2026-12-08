// Schwung – Rechenkern: Route aufbereiten, Höhenprofil bereinigen, Fahrtipps berechnen.
// Läuft im Browser (window.Engine) und in Node (module.exports) für Tests.
(function (root) {
  const R = 6371000;
  const rad = d => d * Math.PI / 180;

  function dist(a, b) { // a,b = [lat, lon]
    const dLat = rad(b[0] - a[0]), dLon = rad(b[1] - a[1]);
    const h = Math.sin(dLat / 2) ** 2 + Math.cos(rad(a[0])) * Math.cos(rad(b[0])) * Math.sin(dLon / 2) ** 2;
    return 2 * R * Math.asin(Math.sqrt(h));
  }

  // Linienzug in gleich lange Abschnitte teilen. Ergebnis: [{lat, lon, s}]
  function resample(coords, step) {
    const out = [{ lat: coords[0][0], lon: coords[0][1], s: 0 }];
    let acc = 0, next = step;
    for (let i = 1; i < coords.length; i++) {
      const a = coords[i - 1], b = coords[i], d = dist(a, b);
      if (d === 0) continue;
      while (acc + d >= next) {
        const t = (next - acc) / d;
        out.push({ lat: a[0] + (b[0] - a[0]) * t, lon: a[1] + (b[1] - a[1]) * t, s: next });
        next += step;
      }
      acc += d;
    }
    const last = coords[coords.length - 1];
    if (acc - out[out.length - 1].s > step * 0.3) out.push({ lat: last[0], lon: last[1], s: acc });
    return out;
  }

  // Lineare Interpolation eines groben Höhenrasters auf ein feines.
  function interp(coarseS, coarseE, s) {
    if (s <= coarseS[0]) return coarseE[0];
    let lo = 0, hi = coarseS.length - 1;
    if (s >= coarseS[hi]) return coarseE[hi];
    while (hi - lo > 1) { const m = (lo + hi) >> 1; if (coarseS[m] <= s) lo = m; else hi = m; }
    const t = (s - coarseS[lo]) / (coarseS[hi] - coarseS[lo]);
    return coarseE[lo] + (coarseE[hi] - coarseE[lo]) * t;
  }

  // Geländemodell sieht unter Brücken das Tal und über Tunneln den Berg.
  // Autobahnen sind selten steiler als ~7 %, also Sprünge begrenzen und glätten.
  function windowed(a, k, fn) {
    const n = a.length, out = new Array(n);
    for (let i = 0; i < n; i++) {
      let v = a[i];
      for (let j = Math.max(0, i - k); j <= Math.min(n - 1, i + k); j++) v = fn(v, a[j]);
      out[i] = v;
    }
    return out;
  }
  function cleanElevation(elev, step, maxGrade = 0.07, smoothM = 250) {
    const n = elev.length, lim = maxGrade * step;
    // Täler unter Brücken (schmaler als ~900 m) zuschütten, Buckel über Tunneln (~700 m) abtragen
    const kc = Math.round(450 / step), ko = Math.round(350 / step);
    let e = windowed(windowed(elev, kc, Math.max), kc, Math.min);
    e = windowed(windowed(e, ko, Math.min), ko, Math.max);
    const f = e.slice(), b = e.slice();
    for (let i = 1; i < n; i++) f[i] = Math.min(Math.max(f[i], f[i - 1] - lim), f[i - 1] + lim);
    for (let i = n - 2; i >= 0; i--) b[i] = Math.min(Math.max(b[i], b[i + 1] - lim), b[i + 1] + lim);
    const m = f.map((v, i) => (v + b[i]) / 2);
    const k = Math.max(1, Math.round(smoothM / step / 2));
    const out = new Array(n);
    let sum = 0, cnt = 0;
    for (let i = 0; i < Math.min(n, k); i++) { sum += m[i]; cnt++; }
    for (let i = 0; i < n; i++) {
      if (i + k < n) { sum += m[i + k]; cnt++; }
      if (i - k - 1 >= 0) { sum -= m[i - k - 1]; cnt--; }
      out[i] = sum / cnt;
    }
    return out;
  }

  // Profil: {s:[], e:[], lat:[], lon:[], step, length}
  function makeProfile(pts, elev, step) {
    return {
      step, length: pts[pts.length - 1].s,
      s: pts.map(p => p.s), lat: pts.map(p => p.lat), lon: pts.map(p => p.lon), e: elev
    };
  }

  function elevAt(P, s) {
    const i = Math.min(P.e.length - 1, Math.max(0, s / P.step));
    const lo = Math.floor(i), hi = Math.min(P.e.length - 1, lo + 1), t = i - lo;
    return P.e[lo] + (P.e[hi] - P.e[lo]) * t;
  }

  // Mittlere Steigung (Anteil, 0.03 = 3 %) zwischen s und s+len
  function gradeOver(P, s, len) {
    const a = Math.max(0, Math.min(P.length, s)), b = Math.max(0, Math.min(P.length, s + len));
    if (b - a < P.step) return 0;
    return (elevAt(P, b) - elevAt(P, a)) / (b - a);
  }

  // Wo bin ich auf der Route? Sucht zuerst in der Nähe der letzten Position.
  function locate(P, lat, lon, lastIdx) {
    const n = P.s.length;
    const scan = (from, to, stride) => {
      let best = -1, bd = Infinity;
      for (let i = Math.max(0, from); i < Math.min(n, to); i += stride) {
        const d = dist([lat, lon], [P.lat[i], P.lon[i]]);
        if (d < bd) { bd = d; best = i; }
      }
      return { i: best, d: bd };
    };
    let r = lastIdx != null ? scan(lastIdx - 10, lastIdx + 120, 1) : { i: -1, d: Infinity };
    if (r.d > 120) {
      const g = scan(0, n, 4);
      const f = scan(g.i - 6, g.i + 7, 1);
      if (f.d < r.d) r = f;
    }
    return { idx: r.i, s: P.s[r.i], off: r.d };
  }

  const roundM = d => d >= 1000 ? (Math.round(d / 100) / 10).toString().replace('.', ',') + ' Kilometern' : (Math.max(50, Math.round(d / 50) * 50)) + ' Metern';

  // Kern: was soll der Fahrer jetzt tun?
  // v in m/s, cfg.target in km/h, cfg.tol in km/h
  function advise(P, s, v, cfg) {
    const target = cfg.target / 3.6, tol = (cfg.tol ?? 10) / 3.6;
    const vv = v > 5 ? v : target;
    const UP = 0.022, DOWN = -0.022, FLAT = 0.006;
    const gNow = gradeOver(P, s, 250);
    const look = Math.max(500, vv * 25);
    const res = { gNow, mode: 'KONSTANT', title: 'Gleichmäßig', text: 'Tempo halten, Pedal ruhig.', why: 'Hier ist es eben. Gleichmäßiges Tempo ohne Gasstöße spart am meisten.', say: null, key: 'flat', next: null };

    const firstAhead = (test, from, to, win) => {
      for (let x = s + from; x <= Math.min(P.length - win, s + to); x += P.step) if (test(gradeOver(P, x, win))) return x - s;
      return null;
    };

    // Länge und Höhenunterschied eines Abschnitts ab x, solange test(grade) gilt
    const extent = (x, test) => {
      let y = x;
      while (y < P.length - 200 && test(gradeOver(P, y, 200))) y += P.step;
      const len = y - x, hm = Math.round(elevAt(P, y) - elevAt(P, x));
      return { len, hm, txt: len >= 1000 ? (len / 1000).toFixed(1).replace('.', ',') + ' km' : Math.round(len / 50) * 50 + ' m' };
    };

    if (s >= P.length - 100) return { ...res, mode: 'ZIEL', title: 'Ziel erreicht', text: 'Route zu Ende.', key: 'end', why: 'Du bist angekommen.', say: 'Route zu Ende.' };

    if (gNow >= UP * 0.7) {
      // Am Berg: Kuppe suchen
      const dCrest = firstAhead(g => g < FLAT, 0, look * 1.6, 300);
      const pct = Math.round(gNow * 100);
      if (dCrest != null && dCrest <= Math.max(200, vv * 9)) {
        return { ...res, mode: 'ROLLEN', title: 'Gas weg', text: `Kuppe in ${roundM(dCrest).replace(' Metern', ' m').replace(' Kilometern', ' km')} – vom Gas, Gang drin lassen.`, say: 'Kuppe kommt. Gas weg, Gang drin lassen.', key: 'crest', why: 'Oben wird es gleich flach oder geht runter. Dein Schwung trägt dich über die Kuppe – Gas jetzt wäre verschenkter Sprit.', next: { what: 'Kuppe', d: dCrest } };
      }
      return { ...res, mode: 'HALTEN', title: 'Pedal halten', text: `Steigung ${pct} % – Gaspedal ruhig halten, Tempo darf bis ${Math.round(cfg.target - (cfg.tol ?? 10))} km/h fallen. Nicht runterschalten.`, say: `Steigung, ${pct} Prozent. Pedal ruhig halten, Tempo darf etwas fallen.`, key: 'climb', why: (() => { const x = extent(s, g => g > FLAT); return `Noch ${x.txt} bergauf (+${x.hm} m). Am Berg das Tempo mit viel Gas zu halten kostet am meisten Sprit. Lieber etwas Tempo verlieren – bergab holst du es gratis zurück.`; })(), next: dCrest != null ? { what: 'Kuppe', d: dCrest } : null };
    }

    if (gNow <= DOWN * 0.7) {
      const dEnd = firstAhead(g => g > -FLAT, 0, look, 250);
      if (v > target + tol + 3) {
        return { ...res, mode: 'BREMSEN', title: 'Zu schnell', text: 'Gefälle – Tempo über Wunsch. Sanft mit Motorbremse oder Bremse abfangen.', say: 'Zu schnell. Sanft abbremsen.', key: 'toofast', why: 'Bergab bist du über deinem Wunschtempo. Sicherheit geht vor – kurz abfangen.', next: dEnd != null ? { what: 'Ende Gefälle', d: dEnd } : null };
      }
      if (dEnd != null && dEnd <= Math.max(150, vv * 5)) {
        return { ...res, mode: 'GAS', title: 'Wieder Gas', text: 'Gefälle endet – Schwung mitnehmen, sanft wieder Gas.', say: 'Gefälle endet. Sanft wieder Gas.', key: 'descent-end', why: 'Unten nimmst du den Schwung mit in die Ebene. Erst jetzt wieder sanft Gas, dann reicht wenig.', next: { what: 'Ende Gefälle', d: dEnd } };
      }
      return { ...res, mode: 'ROLLEN', title: 'Rollen lassen', text: `Gefälle ${Math.round(-gNow * 100)} % – vom Gas, Gang drin lassen. So verbraucht der Motor nichts.`, say: 'Gefälle. Rollen lassen, Gang drin.', key: 'descent', why: (() => { const x = extent(s, g => g < -FLAT); return `Noch ${x.txt} bergab (${x.hm} m). Gang drin, Fuß weg = Schubabschaltung: der Motor spritzt keinen Tropfen ein und die Schwerkraft schiebt dich.`; })(), next: dEnd != null ? { what: 'Ende Gefälle', d: dEnd } : null };
    }

    // Flach: nach vorne schauen
    const dClimb = firstAhead(g => g >= UP, 0, look, 500);
    const dDesc = firstAhead(g => g <= DOWN, 0, look, 400);
    if (dDesc != null && (dClimb == null || dDesc < dClimb) && dDesc <= Math.max(250, vv * 10)) {
      return { ...res, mode: 'ROLLEN', title: 'Früh vom Gas', text: `Gefälle in ${roundM(dDesc).replace(' Metern', ' m').replace(' Kilometern', ' km')} – schon jetzt vom Gas, der Berg schiebt gleich.`, say: `In ${roundM(dDesc)} geht es bergab. Schon jetzt vom Gas.`, key: 'pre-descent', why: (() => { const x = extent(s + dDesc, g => g < -FLAT); return `Gleich geht es ${x.txt} bergab (${x.hm} m). Was du jetzt noch an Gas gibst, macht der Berg gleich sowieso gratis.`; })(), next: { what: 'Gefälle', d: dDesc } };
    }
    if (dClimb != null && dClimb <= Math.max(300, vv * 15)) {
      const cg = Math.round(gradeOver(P, s + dClimb, 600) * 100);
      const may = v < target + tol - 1;
      return { ...res, mode: 'GAS', title: may ? 'Schwung holen' : 'Tempo halten', text: `Steigung (${cg} %) in ${roundM(dClimb).replace(' Metern', ' m').replace(' Kilometern', ' km')} – ${may ? `sanft auf bis zu ${Math.round(cfg.target + (cfg.tol ?? 10))} km/h beschleunigen.` : 'Schwung reicht, Tempo halten.'}`, say: may ? `In ${roundM(dClimb)} kommt eine Steigung. Jetzt sanft Schwung holen.` : `In ${roundM(dClimb)} kommt eine Steigung. Tempo halten.`, key: 'pre-climb', why: (() => { const x = extent(s + dClimb, g => g > FLAT); return `Vor dir geht es ${x.txt} bergauf (+${x.hm} m). Schwung, den du jetzt in der Ebene holst, kostet wenig – am Berg müsstest du dafür viel mehr Gas geben.`; })(), next: { what: 'Steigung', d: dClimb } };
    }
    if (v > 5 && v < target - tol) {
      return { ...res, mode: 'GAS', title: 'Sanft beschleunigen', text: `Flach – zügig, aber gleichmäßig auf ${cfg.target} km/h.`, key: 'slow', why: 'Du bist unter deinem Wunschtempo. Gleichmäßig beschleunigen, ohne Vollgas.', next: (dClimb ?? dDesc) != null ? { what: dClimb != null ? 'Steigung' : 'Gefälle', d: dClimb ?? dDesc } : null };
    }
    const nx = [[dClimb, 'Steigung'], [dDesc, 'Gefälle']].filter(a => a[0] != null).sort((a, b) => a[0] - b[0])[0];
    return { ...res, next: nx ? { what: nx[1], d: nx[0] } : null };
  }

  // Grobe Ersparnis-Schätzung ist bewusst nicht drin: ohne Verbrauchsdaten wäre sie geraten.

  const api = { dist, resample, interp, cleanElevation, makeProfile, elevAt, gradeOver, locate, advise };
  if (typeof module !== 'undefined') module.exports = api; else root.Engine = api;
})(this);
