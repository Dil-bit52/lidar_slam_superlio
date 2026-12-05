// Checks the result report (docs/demo/report.js) in both languages: every section and value is
// there, text from the bag (names, topics, settings) is escaped (a bag named like markup cannot put
// markup or scripts into the page), only data-URL images are embedded, and the page has no script.
//
//   node web/report_check.mjs
import { buildReportHtml } from '../docs/demo/report.js';
import { setLanguage, t } from '../docs/demo/i18n.js';

const image = 'data:image/jpeg;base64,/9j/4AAQSkZJRgABAQAAAQABAAD/2w==';
const data = {
  created: '2026-12-01 10:00',
  source: { name: '<script>alert(1)</script>.bag', topics: '/livox/lidar, /livox/imu' },
  sensor: 'Livox MID-360',
  settings: { voxel_size: 0.5, base_frame: '"><img src=x onerror=alert(1)>', extrinsic_lidar2base_quat_xyzw_xyz: [0, 0, 0, 1, 0, 0, 0] },
  stats: { scans: '600 / 600', seconds: 59.9, distance: 177.9, points: 1682312, loops: 1, drift: 4.09 },
  quality: { verdict: 'ready', lines: ['Walls and floors are 4.6 cm thick on average.'] },
  issues: [
    { text: 'Data is missing for 1.2 s at 6.9 s.', next: 'Check the recording.', image },
    { text: 'Second', next: 'x', image: 'javascript:alert(1)' },
  ],
  overview: image,
  origin: { latitude: 35.681236, longitude: 139.767125 },
  autoware: { lanes: 7, width: 3.5, speed: 10 },
};
const failures = [];
for (const lang of ['en', 'ja']) {
  setLanguage(lang);
  const html = buildReportHtml(data, t, lang);
  const must = [t('rep_summary'), t('rep_overview'), t('rep_quality'), t('report_title'), t('rep_location'), t('rep_autoware'),
    t('rep_settings'), '1,682,312', '177.9 m', '59.9 s', '35.6812360', 'openstreetmap.org/?mlat=35.6812360&amp;mlon=139.7671250',
    '&lt;script&gt;alert(1)&lt;/script&gt;.bag', '&quot;&gt;&lt;img src=x onerror=alert(1)&gt;', 'Data is missing for 1.2 s'];
  for (const text of must) if (!html.includes(text)) failures.push(`${lang}: missing ${text}`);
  if (/<script/i.test(html)) failures.push(`${lang}: a <script> tag`);
  if (html.includes('javascript:')) failures.push(`${lang}: a non-data image URL was embedded`);
  if ((html.match(/<img /g) || []).length !== 2) failures.push(`${lang}: expected 2 images (overview, first issue)`);
  if (!html.startsWith('<!doctype html>') || !html.includes(`<html lang="${lang}">`)) failures.push(`${lang}: document head`);
  const none = buildReportHtml({ stats: {}, issues: [] }, t, lang);
  if (!none.includes(t('rep_quality_none')) || !none.includes(t('report_none'))) failures.push(`${lang}: empty report texts`);
}
if (failures.length) {
  console.error(failures.join('\n'));
  process.exit(1);
}
console.log('report OK: both languages, escaped, data-URL images only, no scripts');
