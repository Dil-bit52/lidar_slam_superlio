// The result report: one self-contained HTML page (inline styles, images as data URLs, no
// scripts) that tells someone who was not there what was mapped and how well. It covers:
// - the map from above with the trajectory;
// - the quality check;
// - what may have gone wrong while mapping (with a close-up of each place);
// - the sensor and settings;
// - the GNSS origin;
// - what the Autoware export holds.
// The page gathers the values and renders the images (index.html); this builds the text, in the
// page's language.
//
//   buildReportHtml(data, t, lang) -> HTML string
//     data: { title, created (ISO), source: { kind, name, topics }, sensor, settings: {key: value},
//       stats: { scans, seconds, distance, points, submaps, loops, drift }, quality: { verdict, lines[] } | null,
//       issues: [{ text, next, image }], overview (data URL) | null, origin: { latitude, longitude } | null,
//       autoware: { lanes, width, speed } | null }
//     t(key, params): the page's translations (i18n.js)

const ESCAPES = { '&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;', "'": '&#39;' };
export const escapeHtml = (value) => String(value ?? '').replace(/[&<>"']/g, (c) => ESCAPES[c]);
const isImage = (url) => typeof url === 'string' && /^data:image\/(png|jpeg|webp);base64,[A-Za-z0-9+/=]+$/.test(url);

export function buildReportHtml(data, t, lang = 'en') {
  const e = escapeHtml;
  const row = (label, value) => `<tr><th>${e(label)}</th><td>${e(value)}</td></tr>`;
  const s = data.stats || {};
  const sections = [];

  sections.push(`<section><h2>${e(t('rep_summary'))}</h2><table>
    ${row(t('rep_source'), data.source ? `${data.source.name}${data.source.topics ? ` (${data.source.topics})` : ''}` : '–')}
    ${row(t('rep_sensor'), data.sensor || '–')}
    ${row(t('rep_scans'), s.scans ?? '–')}
    ${row(t('rep_duration'), s.seconds != null ? `${Number(s.seconds).toFixed(1)} s` : '–')}
    ${row(t('rep_distance'), s.distance != null ? `${Number(s.distance).toFixed(1)} m` : '–')}
    ${row(t('rep_points'), s.points != null ? Number(s.points).toLocaleString(lang === 'ja' ? 'ja-JP' : 'en-US') : '–')}
    ${row(t('rep_loops'), s.loops != null ? t('rep_loops_value', { n: s.loops, m: Number(s.drift || 0).toFixed(2) }) : t('off'))}
  </table></section>`);

  if (isImage(data.overview)) {
    sections.push(`<section><h2>${e(t('rep_overview'))}</h2><img class="map" src="${data.overview}" alt="${e(t('rep_overview'))}">
      <p class="note">${e(t('rep_overview_note'))}</p></section>`);
  }

  const q = data.quality;
  sections.push(`<section><h2>${e(t('rep_quality'))}</h2>${q ?
    `<p class="badge ${e(q.verdict)}">${e(t(`quality_${q.verdict}`))}</p><ul>${q.lines.map((l) => `<li>${e(l)}</li>`).join('')}</ul>` :
    `<p class="note">${e(t('rep_quality_none'))}</p>`}</section>`);

  const issues = data.issues || [];
  sections.push(`<section><h2>${e(t('report_title'))}</h2>${issues.length ? issues.map((i, k) => `<div class="issue">
      <p><b>${k + 1}.</b> ${e(i.text)}<br><span class="note">${e(i.next)}</span></p>
      ${isImage(i.image) ? `<img src="${i.image}" alt="${e(t('rep_issue_image', { k: k + 1 }))}">` : ''}</div>`).join('') :
    `<p>${e(t('report_none'))}</p>`}</section>`);

  if (data.origin) {
    const lat = Number(data.origin.latitude).toFixed(7);
    const lon = Number(data.origin.longitude).toFixed(7);
    sections.push(`<section><h2>${e(t('rep_location'))}</h2><p>${e(t('rep_origin', { lat, lon }))}
      <a href="https://www.openstreetmap.org/?mlat=${lat}&amp;mlon=${lon}#map=18/${lat}/${lon}">OpenStreetMap</a></p></section>`);
  }

  if (data.autoware) {
    sections.push(`<section><h2>${e(t('rep_autoware'))}</h2><p>${e(t('rep_autoware_text', {
      lanes: data.autoware.lanes, width: data.autoware.width, speed: data.autoware.speed }))}</p></section>`);
  }

  const settings = Object.entries(data.settings || {});
  if (settings.length) {
    sections.push(`<section><h2>${e(t('rep_settings'))}</h2><table class="small">${settings.map(([k, v]) =>
      row(k, typeof v === 'object' ? JSON.stringify(v) : v)).join('')}</table></section>`);
  }

  return `<!doctype html>
<html lang="${e(lang)}"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width, initial-scale=1">
<title>${e(data.title || t('rep_title'))}</title>
<style>
  body { font: 15px/1.55 system-ui, -apple-system, "Segoe UI", "Noto Sans JP", sans-serif; margin: 0; background: #f6f7f9; color: #1d2330; }
  main { max-width: 860px; margin: 0 auto; padding: 24px 16px 48px; }
  h1 { font-size: 24px; margin: 0 0 4px; } h2 { font-size: 17px; margin: 0 0 10px; }
  section { background: #fff; border: 1px solid #e3e6ec; border-radius: 12px; padding: 16px 18px; margin: 14px 0; }
  table { border-collapse: collapse; width: 100%; } th { text-align: left; font-weight: 600; width: 38%; padding: 4px 8px 4px 0; vertical-align: top; }
  td { padding: 4px 0; word-break: break-word; } table.small { font-size: 12.5px; } table.small th { font-weight: 500; color: #555c6b; }
  img { max-width: 100%; border-radius: 8px; display: block; background: #07090e; } img.map { margin-top: 4px; }
  .note { color: #636b7a; font-size: 13px; } .issue { border-top: 1px solid #eceef2; padding: 10px 0; } .issue:first-child { border-top: 0; }
  .issue img { max-width: 420px; margin-top: 6px; }
  .badge { display: inline-block; padding: 2px 12px; border-radius: 999px; font-weight: 600; }
  .badge.ready { background: #dcfce7; color: #166534; } .badge.ready_with_warnings { background: #fef3c7; color: #92400e; }
  .badge.action_required { background: #fee2e2; color: #991b1b; }
  footer { color: #8a909c; font-size: 12px; margin-top: 18px; }
</style></head>
<body><main>
<h1>${e(data.title || t('rep_title'))}</h1>
<p class="note">${e(t('rep_created', { date: data.created || '' }))}</p>
${sections.join('\n')}
<footer>${e(t('rep_footer'))} — https://rsasaki0109.github.io/lidar_slam/</footer>
</main></body></html>
`;
}
