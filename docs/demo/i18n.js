// Text of the browser app in English (default) and Japanese: the page's labels, its status lines,
// and the doctor's findings in plain language (bag_doctor.js gives each a code and its values; the
// technical English stays available under "Technical details").

export const LANGUAGES = { en: 'English', ja: '日本語' };

const UI = {
  title: { en: 'LiDAR SLAM in your browser', ja: 'ブラウザで LiDAR SLAM' },
  docs_link: { en: 'Documentation ↗', ja: 'ドキュメント ↗' },
  lead: {
    en: '<a href="https://github.com/rsasaki0109/lidar_slam">lidar_slam</a> compiled to WebAssembly: RKO-LIO odometry, and the graph_based_slam backend that closes loops and optimizes the pose graph. Map a demo drive or your own rosbag2, then save the map as PCD, PLY, LAS or an Autoware map. Everything runs on this device; nothing is uploaded.',
    ja: '<a href="https://github.com/rsasaki0109/lidar_slam">lidar_slam</a> を WebAssembly にしたものです。RKO-LIO のオドメトリと、ループを閉じて全体を補正する graph_based_slam が、この端末の中で動きます。デモの走行データか自分の rosbag2 から地図を作り、PCD・PLY・LAS・Autoware 用地図で保存できます。データはどこにも送信されません。',
  },
  tab_demo: { en: 'Demo recording', ja: 'デモデータ' },
  hero_title: { en: 'Drop a rosbag2, get a <span>map</span>', ja: 'rosbag2 を置くだけで<span>地図</span>に' },
  hero_sub: {
    en: 'Odometry, loop closure and pose-graph optimization run on this device. Save PCD, PLY, LAS or an Autoware map. Nothing is uploaded.',
    ja: 'オドメトリ・ループ閉じ込み・全体の補正まで、この端末の中で実行します。PCD・PLY・LAS・Autoware 用地図で保存できます。データは送信されません。',
  },
  hero_pick: { en: 'Choose a bag…', ja: 'bag を選ぶ…' },
  hero_demo: { en: 'Try a demo drive', ja: 'デモで試す' },
  hero_hint: {
    en: '.zip, a bag folder, .db3, .mcap or a ROS 1 .bag (or a saved map) · or drop it anywhere · <a href="#" id="hero-folder">choose a folder</a>',
    ja: '.zip・bag フォルダ・.db3・.mcap・ROS 1 の .bag（保存済みの地図も可）に対応 · 画面のどこにでもドロップできます · <a href="#" id="hero-folder">フォルダを選ぶ</a>',
  },
  step_data: { en: 'Data', ja: 'データ' },
  step_map: { en: 'Make the map', ja: '地図を作る' },
  demo_note: { en: 'A public Livox MID-360 drive, mapped right here.', ja: 'Livox MID-360 の公開走行データを、ここで地図にします。' },
  tab_bag: { en: 'Your rosbag2', ja: '自分の rosbag2' },
  dataset_clip60: { en: '60 s drive (7.4 MB)', ja: '60 秒の走行（7.4 MB）' },
  dataset_loop: { en: '4 min drive with a loop (20 MB)', ja: '一周して戻る 4 分の走行（20 MB）' },
  dropzone: {
    en: '<b>Drop your rosbag2 here</b><br>its .zip, its folder, its .db3 / .mcap file, or a ROS 1 .bag — or a saved map (PCD, PLY, LAS, an Autoware map) to view',
    ja: '<b>ここに rosbag2 をドロップ</b><br>.zip、フォルダ、.db3 / .mcap ファイル、または ROS 1 の .bag。保存済みの地図（PCD・PLY・LAS・Autoware 用地図）を開いて見ることもできます',
  },
  bag_intro: {
    en: 'First a check (like <code>lidarslam-map doctor</code>) looks at whether the bag can be mapped, then SLAM makes the map. The bag is read on this device and never uploaded.',
    ja: 'まず地図を作れる bag かを診断し（<code>lidarslam-map doctor</code> と同じ確認）、そのあと SLAM で地図を作ります。bag はこの端末の中だけで読み、送信しません。',
  },
  pick_file: { en: 'Choose file…', ja: 'ファイルを選ぶ…' },
  pick_dir: { en: 'Choose folder…', ja: 'フォルダを選ぶ…' },
  auto_start: { en: 'Make the map right after the check passes', ja: '診断に合格したらすぐ地図を作る' },
  doctor: { en: 'Check', ja: '診断' },
  lidar_topic: { en: 'LiDAR (PointCloud2)', ja: 'LiDAR（PointCloud2）' },
  imu_topic: { en: 'IMU', ja: 'IMU' },
  sensor: { en: 'LiDAR model', ja: 'LiDAR の機種' },
  sensor_livox_mid360: { en: 'Livox MID-360', ja: 'Livox MID-360' },
  sensor_livox_mid360_outdoor: { en: 'Livox MID-360, handheld outdoors', ja: 'Livox MID-360（屋外・手持ち）' },
  sensor_ouster: { en: 'Ouster (OS0 / OS1 / OS2)', ja: 'Ouster（OS0 / OS1 / OS2）' },
  sensor_ntu_viral: { en: 'NTU VIRAL dataset (Ouster OS1-16)', ja: 'NTU VIRAL データセット（Ouster OS1-16）' },
  sensor_velodyne: { en: 'Velodyne (VLP-16 / HDL-32 …)', ja: 'Velodyne（VLP-16 / HDL-32 など）' },
  sensor_hesai: { en: 'Hesai (Pandar / XT32 …)', ja: 'Hesai（Pandar / XT32 など）' },
  sensor_generic: { en: 'Other / not sure', ja: 'その他・わからない' },
  sensor_why_frame: { en: 'Picked from the sensor names in the bag; change it if it is wrong.', ja: 'bag 内のセンサー名から選びました。違う場合は変更してください。' },
  sensor_why_fields: { en: 'Picked from the point data in the bag; change it if it is wrong.', ja: 'bag 内の点群データの形式から選びました。違う場合は変更してください。' },
  keep: { en: 'Points used per scan', ja: '1 スキャンで使う点' },
  keep_1: { en: 'All', ja: 'すべて' },
  keep_2: { en: 'Every 2nd', ja: '2 点に 1 点' },
  keep_4: { en: 'Every 4th (faster)', ja: '4 点に 1 点（速い）' },
  keep_8: { en: 'Every 8th', ja: '8 点に 1 点' },
  advanced: { en: 'Advanced: odometry parameters (RKO-LIO, JSON)', ja: '詳細設定：オドメトリのパラメータ（RKO-LIO、JSON）' },
  loops: { en: 'Loop closure (graph SLAM)', ja: 'ループ閉じ込み（graph SLAM）' },
  start: { en: 'Start', ja: '開始' },
  pause: { en: 'Pause', ja: '一時停止' },
  resume: { en: 'Resume', ja: '再開' },
  speed_1: { en: 'Real time', ja: '実時間' },
  speed_4: { en: '4× real time', ja: '4 倍速' },
  speed_0: { en: 'As fast as possible', ja: '最速' },
  follow: { en: 'Follow', ja: '追従' },
  stat_scans: { en: 'Scans', ja: 'スキャン' },
  stat_time: { en: 'Data time', ja: 'データ時間' },
  stat_speed: { en: 'Processing speed', ja: '処理速度' },
  stat_dist: { en: 'Distance', ja: '移動距離' },
  stat_points: { en: 'Map points', ja: '地図の点数' },
  stat_submaps: { en: 'Submaps', ja: 'サブマップ' },
  stat_loops: { en: 'Loop closures', ja: 'ループ閉じ込み' },
  save_map: { en: 'Save the map', ja: '地図を保存' },
  format: { en: 'Format', ja: '形式' },
  voxel: { en: 'Voxel filter', ja: '間引き（ボクセル）' },
  voxel_none: { en: 'None', ja: 'なし' },
  download: { en: 'Download', ja: 'ダウンロード' },
  credit: {
    en: 'Yellow: trajectory, green: loop closures. Drag to orbit, scroll to zoom.',
    ja: '黄：軌跡、緑：ループ閉じ込み。ドラッグで回転、スクロールで拡大縮小。',
  },
  credit_data: {
    en: 'Data: Livox MID-360 public driving recording (<a href="https://zenodo.org/records/14841855">Zenodo 14841855</a>, CC BY 4.0), thinned. ',
    ja: 'データ：Livox MID-360 の公開走行データ（<a href="https://zenodo.org/records/14841855">Zenodo 14841855</a>、CC BY 4.0）を間引いたもの。',
  },
  drop_overlay: { en: 'Drop the rosbag2 to map it', ja: 'ドロップすると地図を作ります' },
  technical: { en: 'Technical details', ja: '技術的な詳細' },
  // Dynamic text.
  running: { en: 'Running…', ja: '実行中…' },
  done: { en: 'Done', ja: '完了' },
  finishing_loops: { en: 'Finishing the loop closure…', ja: 'ループ閉じ込みを仕上げ中…' },
  reading_bag: { en: 'Reading the bag…', ja: 'bag を読み込み中…' },
  unzipping: { en: 'Unzipping {done} / {total} MB…', ja: '展開中 {done} / {total} MB…' },
  choose_bag_first: { en: 'Choose a bag first', ja: 'まず bag を選んでください' },
  fix_bag_first: { en: 'Fix the bag first', ja: 'bag の修正が必要です' },
  off: { en: 'off', ja: 'オフ' },
  realtime: { en: '{x}× real time', ja: '実時間の {x} 倍' },
  optimizations: { en: '{loops} ({n} optimizations)', ja: '{loops}（最適化 {n} 回）' },
  points_saved: { en: '{n} points', ja: '{n} 点' },
  params_invalid: { en: 'The advanced parameters are not valid JSON: {error}', ja: '詳細設定が JSON として正しくありません：{error}' },
  status_ready: { en: 'ready', ja: '準備完了' },
  status_ready_with_warnings: { en: 'ready, with notes', ja: '準備完了（注意あり）' },
  status_action_required: { en: 'needs fixing', ja: '要修正' },
  fmt_pcd: { en: 'Map: PCD (binary)', ja: '地図：PCD（バイナリ）' },
  fmt_ply: { en: 'Map: PLY (binary)', ja: '地図：PLY（バイナリ）' },
  fmt_las: { en: 'Map: LAS 1.2', ja: '地図：LAS 1.2' },
  fmt_autoware: { en: 'Map: Autoware pointcloud_map (zip)', ja: '地図：Autoware 用 pointcloud_map（zip）' },
  fmt_tum: { en: 'Trajectory: TUM text', ja: '軌跡：TUM テキスト' },
  autoware_note: {
    en: '{n} points in {tiles} tiles of 20 m (pointcloud_map/, metadata, map_projector_info.yaml, map.pcd)',
    ja: '{n} 点、20 m タイル {tiles} 枚（pointcloud_map/、メタデータ、map_projector_info.yaml、map.pcd）',
  },
  quality_run: { en: 'Check map quality', ja: '地図の品質を確認' },
  quality_again: { en: 'Check again', ja: 'もう一度確認' },
  quality_running: { en: 'Checking…', ja: '確認中…' },
  quality_color: { en: 'Colour the map by sharpness', ja: 'くっきり度で地図を色分け' },
  quality_sharp: { en: 'sharp', ja: 'くっきり' },
  quality_blurred: { en: 'blurred', ja: 'ぼやけ' },
  quality_not_flat: { en: 'not flat', ja: '平面でない' },
  quality_ready: { en: 'sharp', ja: 'くっきり' },
  quality_ready_with_warnings: { en: 'check the notes', ja: '注意あり' },
  quality_action_required: { en: 'blurred', ja: 'ぼやけ' },
  quality_thickness: {
    en: 'Walls and floors are {cm} cm thick on average (95% of them under {p95} cm); under 8.5 cm counts as sharp.',
    ja: '壁や床の厚みは平均 {cm} cm（95% が {p95} cm 以下）です。8.5 cm 以下ならくっきりしています。',
  },
  quality_not_meaningful: {
    en: 'Too few flat surfaces (walls, floors) to judge the sharpness, as in vegetation or open fields.',
    ja: '壁や床のような平面が少なく、くっきり度を判定できません（植生や開けた場所など）。',
  },
  quality_coverage: { en: 'Flat surfaces cover {pct}% of the map (indoor maps pass at 30%).', ja: '地図の {pct}% が平面です（屋内の地図は 30% 以上で合格）。' },
  quality_entropy: {
    en: 'Point spread (mean map entropy): {mme}; lower is crisper, indoor maps pass at −0.80 or below.',
    ja: '点のばらつき（平均マップエントロピー）：{mme}。低いほどくっきりで、屋内の地図は −0.80 以下で合格です。',
  },
  quality_profile: {
    en: 'graph_based_slam\'s map_quality_report on {n} points (0.1 m), judged by the indoor_construction profile.',
    ja: 'graph_based_slam の map_quality_report を {n} 点（0.1 m 間引き）で実行し、indoor_construction プロファイルで判定しました。',
  },
  osm_show: { en: 'Show on OpenStreetMap', ja: 'OpenStreetMap の上に表示' },
  osm_note: {
    en: 'Loads map tiles of this area from openstreetmap.org (your bag stays on this device).',
    ja: 'この付近の地図タイルを openstreetmap.org から読み込みます（bag はこの端末から出ません）。',
  },
  osm_credit: {
    en: 'Map tiles <a href="https://www.openstreetmap.org/copyright">© OpenStreetMap contributors</a>. ',
    ja: '地図タイル <a href="https://www.openstreetmap.org/copyright">© OpenStreetMap contributors</a>。',
  },
  report_title: { en: 'What happened while mapping', ja: '地図づくりの振り返り' },
  report_clean: { en: 'no problems', ja: '問題なし' },
  report_issues: { en: '{n} to check', ja: '確認 {n} 件' },
  report_none: { en: 'No gaps, jumps or featureless stretches were found.', ja: 'データの欠け・位置の飛び・特徴の少ない区間は見つかりませんでした。' },
  report_show: { en: 'Show on the map', ja: '地図で見る' },
  report_loops: {
    en: 'Loop closure recognised {n} revisited place(s) and corrected up to {m} m of accumulated drift.',
    ja: 'ループ閉じ込みで {n} か所の再訪を認識し、たまったずれを最大 {m} m 補正しました。',
  },
  issue_gap: { en: 'Data is missing for {s} s at {t} s.', ja: '{t} 秒の地点でデータが {s} 秒間抜けています。' },
  issue_gap_next: {
    en: 'The map may have a step or a jump there. Check that the recording did not drop messages (a slow disk, a busy network).',
    ja: 'その場所で地図に段差やずれがあるかもしれません。記録時にメッセージが落ちていないか（ディスクが遅い、ネットワークが混んでいた等）確認してください。',
  },
  issue_jump: { en: 'The position jumped by {m} m (turned {deg}°) at {t} s.', ja: '{t} 秒の地点で位置が {m} m 飛びました（向きの変化 {deg}°）。' },
  issue_jump_next: {
    en: 'The odometry probably lost track. Check the map there; moving more slowly, or with more structure in view, avoids this.',
    ja: '位置の推定が一瞬見失った可能性があります。その場所の地図を確認してください。ゆっくり動く、周りに物が見える状態で記録すると防げます。',
  },
  issue_weak_geometry: {
    en: 'For {s} s from {t} s the scans could not tell how far you moved (a long corridor, tunnel or open area).',
    ja: '{t} 秒から {s} 秒間、スキャンから移動距離を判断できませんでした（長い廊下・トンネル・開けた場所など）。',
  },
  issue_weak_geometry_next: {
    en: 'The map is probably too short there. Record that stretch with something to see along the way (doors, objects), or return to a known place so loop closure can fix it.',
    ja: 'その区間は地図が実際より短くなっている可能性があります。途中に目印（ドアや物）が見えるように記録するか、知っている場所に戻ってループ閉じ込みで補正できるようにしてください。',
  },
  issue_dropped: { en: 'The odometry skipped {n} scan(s), first at {t} s.', ja: '{t} 秒から、スキャンを {n} 回読み飛ばしました。' },
  issue_dropped_next: {
    en: 'Usually scans the odometry could not use (too few points, broken data). Check the map there.',
    ja: '多くは使えないスキャン（点が少ない、データが壊れている）です。その場所の地図を確認してください。',
  },
  lanelet_kept_note: { en: '+ lanelet2_map.osm (kept from the opened map)', ja: '＋ lanelet2_map.osm（開いた地図のものをそのまま）' },
  lanes_title: { en: 'Lanes for Autoware (lanelet2_map.osm)', ja: 'Autoware 用の車線（lanelet2_map.osm）' },
  lanes_kept: { en: 'The opened map\'s own lanelet2 map is kept.', ja: '開いた地図の lanelet2 地図をそのまま使います。' },
  lanes_replace: { en: 'Replace it with a lane along the trajectory', ja: '走行経路に沿った車線に置き換える' },
  lane_width: { en: 'Lane width (m)', ja: '車線の幅（m）' },
  lane_speed: { en: 'Speed limit (km/h)', ja: '制限速度（km/h）' },
  lane_segment: { en: 'Lanelet length (m)', ja: '1 区間の長さ（m）' },
  lane_from: { en: 'Start along the path', ja: '経路上の始点' },
  lane_to: { en: 'End along the path', ja: '経路上の終点' },
  lanes_show: { en: 'Show the lanes on the map', ja: '車線を地図に表示' },
  lanes_summary: { en: 'A {m} m lane in {n} lanelets.', ja: '長さ {m} m の車線、{n} 区間。' },
  lanes_none: { en: 'The chosen stretch is too short for a lane.', ja: '選んだ区間が短すぎて車線を作れません。' },
  rep_save: { en: 'Save a report to share (HTML)', ja: '共有用のレポートを保存（HTML）' },
  rep_title: { en: 'LiDAR map report', ja: 'LiDAR 地図レポート' },
  rep_created: { en: 'Made with lidar_slam in the browser on {date}.', ja: '{date} にブラウザ版 lidar_slam で作成。' },
  rep_summary: { en: 'Summary', ja: '概要' },
  rep_source: { en: 'Data', ja: 'データ' },
  rep_sensor: { en: 'LiDAR model', ja: 'LiDAR の機種' },
  rep_scans: { en: 'Scans', ja: 'スキャン' },
  rep_duration: { en: 'Recording time', ja: '記録時間' },
  rep_distance: { en: 'Distance travelled', ja: '移動距離' },
  rep_points: { en: 'Map points', ja: '地図の点数' },
  rep_loops: { en: 'Loop closure', ja: 'ループ閉じ込み' },
  rep_loops_value: { en: '{n} revisited place(s), up to {m} m of drift corrected', ja: '再訪 {n} か所、ずれを最大 {m} m 補正' },
  rep_overview: { en: 'The map from above', ja: '上から見た地図' },
  rep_overview_note: { en: 'Colours show height; the yellow line is the path travelled.', ja: '色は高さ、黄色の線は通った経路です。' },
  rep_quality: { en: 'Map quality', ja: '地図の品質' },
  rep_quality_none: { en: 'The quality check was not run before saving this report.', ja: 'このレポートの保存前に品質確認は行われていません。' },
  rep_issue_image: { en: 'The place of item {k}, from above', ja: '項目 {k} の場所（上から）' },
  rep_location: { en: 'Location', ja: '場所' },
  rep_origin: { en: 'Placed on the globe at {lat}, {lon} (the map origin).', ja: '地図の原点：{lat}, {lon}。' },
  rep_autoware: { en: 'For Autoware', ja: 'Autoware 用' },
  rep_autoware_text: {
    en: 'The Autoware export holds the point cloud in 20 m tiles and a lane along the path: {lanes} lanelets, {width} m wide, {speed} km/h.',
    ja: 'Autoware 用の書き出しには、20 m タイルの点群地図と経路に沿った車線（{lanes} 区間、幅 {width} m、{speed} km/h）が入ります。',
  },
  rep_settings: { en: 'Settings used (for engineers)', ja: '使った設定（技術者向け）' },
  rep_opened_map: { en: 'An opened map ({n} file(s))', ja: '開いた地図（{n} ファイル）' },
  rep_footer: { en: 'lidar_slam — LiDAR SLAM in the browser', ja: 'lidar_slam — ブラウザで LiDAR SLAM' },
  opening_map: { en: 'Opening the map…', ja: '地図を開いています…' },
  map_opened: { en: 'Opened a map: {n} points from {files} file(s).', ja: '地図を開きました：{files} ファイル、{n} 点。' },
  map_thinned: { en: 'Every {k}th point is shown and used.', ja: '{k} 点に 1 点を表示・使用しています。' },
  map_has_lanelet: { en: 'Its lanelet2 map is kept for the Autoware export.', ja: '含まれていた lanelet2 地図を Autoware 用の書き出しに使います。' },
  geo_from_file: {
    en: 'Placed on the globe by its map_projector_info.yaml: origin {lat}, {lon}.',
    ja: 'map_projector_info.yaml で地球上に配置しました：原点 {lat}, {lon}。',
  },
  err_map_empty: { en: 'No points could be read from these files ({error}).', ja: 'これらのファイルから点群を読めませんでした（{error}）。' },
  err_map_laz: {
    en: 'LAZ (compressed LAS) cannot be opened in the browser. Save the map as LAS, PCD or PLY.',
    ja: 'LAZ（圧縮 LAS）はブラウザでは開けません。LAS・PCD・PLY で保存した地図を選んでください。',
  },
  lanelet_note: { en: '+ lanelet2_map.osm ({lanelets} lanelets along the path)', ja: '＋ lanelet2_map.osm（走行経路に沿ったレーン {lanelets} 区間）' },
  geo_placed: {
    en: 'Placed on the globe from GNSS: origin {lat}, {lon} ({n} fixes, fit {rms} m). Files are saved east-north-up about that origin.',
    ja: 'GNSS で地球上に配置しました：原点 {lat}, {lon}（{n} 点、ずれ {rms} m）。ファイルはこの原点の東・北・上の座標で保存します。',
  },
  geo_no_fix: {
    en: 'The GNSS never had a usable fix, so the map stays in its own frame.',
    ja: 'GNSS が一度も測位できていないため、地図は独自の座標のままです。',
  },
  geo_few_pairs: {
    en: 'Too few GNSS fixes during the drive to place the map; it stays in its own frame.',
    ja: '走行中の GNSS 測位が少なすぎて地図を配置できません。地図は独自の座標のままです。',
  },
  geo_short: {
    en: 'The drive is too short (under 5 m) to tell its heading from GNSS; the map stays in its own frame.',
    ja: '走行が短すぎて（5 m 未満）GNSS から向きを決められません。地図は独自の座標のままです。',
  },
  err_storage_full: {
    en: 'This browser has too little free storage to unzip the bag ({size} GB). Unzip it on your computer and choose its .db3 or .mcap file instead.',
    ja: 'ブラウザの空き容量が足りず、bag（{size} GB）を展開できません。パソコンで解凍してから、中の .db3 か .mcap ファイルを選んでください。',
  },
  err_no_storage: {
    en: 'Choose a rosbag2 (its .zip, its folder, or its .db3/.mcap file) or a ROS 1 .bag.',
    ja: 'rosbag2（.zip、フォルダ、または .db3 / .mcap ファイル）か ROS 1 の .bag を選んでください。',
  },
  err_bad_cloud: {
    en: 'The map could not use one of the point clouds (details in the browser console).',
    ja: '点群の 1 つを地図に使えませんでした（詳しくはブラウザのコンソールに出ています）。',
  },
};

let current = 'en';

export function setLanguage(lang) { current = LANGUAGES[lang] ? lang : 'en'; }
export function language() { return current; }

// Whether `key` has text in `lang` (web/i18n_check.mjs).
export function hasText(key, lang) { return !!(UI[key] && UI[key][lang]); }

// The text of `key` in the current language, with {name} replaced by params.name.
export function t(key, params = {}) {
  const entry = UI[key];
  const text = entry ? (entry[current] || entry.en) : key;
  return text.replace(/\{(\w+)\}/g, (m, name) => (params[name] !== undefined ? String(params[name]) : m));
}

const fmtHz = (hz) => (hz ? (hz >= 20 ? Math.round(hz) : hz.toFixed(1)) : '?');
const num = (n) => (n === undefined || n === null ? '?' : Number(n).toLocaleString(current === 'ja' ? 'ja-JP' : 'en-US'));

// The doctor's findings in plain words: { text, next } for a finding (code, status, params).
const DOCTOR = {
  storage_readable: (p) => ({
    en: [`The bag opened fine (${({ mcap: 'MCAP', ros1: 'ROS 1 .bag' })[p.format] || 'SQLite'} format, ${p.topics} topics).`],
    ja: [`bag を開けました（${({ mcap: 'MCAP', ros1: 'ROS 1 .bag' })[p.format] || 'SQLite'} 形式、トピック ${p.topics} 個）。`],
  }),
  pointcloud_topic: (p) => ({
    en: [`Found the LiDAR point clouds (${num(p.count)} scans${p.livox ? ', in the Livox driver\'s own format, read as is' : ''}${p.velodyne ? ', as raw Velodyne packets, decoded here' : ''}${p.choices > 1 ? '; another LiDAR can be chosen below' : ''}).`],
    ja: [`LiDAR の点群が見つかりました（${num(p.count)} スキャン${p.livox ? '。Livox ドライバ独自の形式のまま読み込みます' : ''}${p.velodyne ? '。Velodyne の生パケットをここで点群に変換します' : ''}${p.choices > 1 ? '。下で別の LiDAR も選べます' : ''}）。`],
  }),
  pointcloud_topic_missing: () => ({
    en: ['There are no LiDAR point clouds in this bag.',
      'Record the LiDAR as point clouds: sensor_msgs/PointCloud2, or for a Livox LiDAR its driver\'s CustomMsg (either xfer_format works).'],
    ja: ['この bag には LiDAR の点群が入っていません。',
      'LiDAR を点群として記録し直してください：sensor_msgs/PointCloud2、Livox ならドライバの CustomMsg でも構いません（xfer_format はどちらでも可）。'],
  }),
  imu_topic: (p) => ({
    en: [`Found the IMU (the motion sensor) data (${num(p.count)} samples${p.choices > 1 ? '; another IMU can be chosen below' : ''}).`],
    ja: [`IMU（動きを測るセンサ）のデータが見つかりました（${num(p.count)} 件${p.choices > 1 ? '。下で別の IMU も選べます' : ''}）。`],
  }),
  imu_topic_missing: () => ({
    en: ['There is no IMU (motion sensor) data. This SLAM needs it together with the LiDAR.',
      'Record the IMU along with the LiDAR. LiDARs with a built-in IMU (such as the Livox MID-360) publish it as its own topic.'],
    ja: ['IMU（動きを測るセンサ）のデータがありません。この SLAM には LiDAR と一緒に必要です。',
      'LiDAR と一緒に IMU も記録してください。IMU を内蔵した LiDAR（Livox MID-360 など）は別のトピックで出しています。'],
  }),
  gnss_topic: (p) => ({
    en: [`Found GNSS positions (${num(p.count)} fixes), so the map will be placed where it was recorded (near ${Number(p.latitude).toFixed(4)}, ${Number(p.longitude).toFixed(4)}).`],
    ja: [`GNSS の位置が見つかりました（${num(p.count)} 件）。地図を記録した場所（${Number(p.latitude).toFixed(4)}, ${Number(p.longitude).toFixed(4)} 付近）に配置します。`],
  }),
  gnss_no_fix: () => ({
    en: ['There is GNSS data, but it has no usable position at the start, so the map will not be placed on the globe.',
      'This is fine for a map on its own. For a georeferenced map, record once the GNSS has a fix.'],
    ja: ['GNSS のデータはありますが、最初のうちに有効な位置がないため、地図を地球上には配置しません。',
      '地図だけなら問題ありません。位置付きの地図にするには、GNSS が測位できてから記録してください。'],
  }),
  ouster_metadata: () => ({
    en: ['Found the Ouster sensor\'s own calibration in the bag, so how the LiDAR and the IMU sit inside it is filled in automatically.'],
    ja: ['bag に Ouster センサー自身のキャリブレーションがあったので、LiDAR と IMU の取り付け位置を自動で設定しました。'],
  }),
  messages_unreadable: (p) => ({
    en: [`The ${p.which === 'lidar' ? 'LiDAR' : 'IMU'} data could not be read; the bag may be damaged.`,
      'Look at it with `ros2 bag info` on a computer with ROS 2, or record it again.'],
    ja: [`${p.which === 'lidar' ? 'LiDAR' : 'IMU'} のデータを読めませんでした。bag が壊れているかもしれません。`,
      'ROS 2 の入ったパソコンで `ros2 bag info` を使って確認するか、記録し直してください。'],
  }),
  pointcloud_xyz_fields: () => ({
    en: ['The point clouds are stored in a layout this SLAM cannot read (it needs x, y, z as 32-bit numbers).',
      'Change the LiDAR driver\'s output format and record again.'],
    ja: ['点群の保存形式がこの SLAM では読めません（x, y, z が 32 ビットの数値である必要があります）。',
      'LiDAR ドライバの出力形式を変えて、記録し直してください。'],
  }),
  pointcloud_timestamp_field: () => ({
    en: ['Every point has its own time, so the movement during each scan can be corrected.'],
    ja: ['点ごとに時刻があるので、スキャン中の動きを補正できます。'],
  }),
  pointcloud_timestamp_field_missing: () => ({
    en: ['The points carry no time of their own, so the movement during each scan cannot be corrected and the map would blur.',
      'Turn on per-point timestamps in the LiDAR driver and record again (Livox: xfer_format 0; Ouster and Velodyne drivers include them by default).'],
    ja: ['点ごとの時刻が記録されていないため、スキャン中の動きを補正できず、地図がぶれてしまいます。',
      'LiDAR ドライバで点ごとの時刻を出す設定にして、記録し直してください（Livox は xfer_format を 0。Ouster や Velodyne のドライバは標準で出ます）。'],
  }),
  pointcloud_big_endian: () => ({
    en: ['The point clouds use a byte order this page cannot read.', 'Convert the bag on a computer with ROS 2.'],
    ja: ['点群のバイト順がこのページでは読めない形式です。', 'ROS 2 の入ったパソコンで bag を変換してください。'],
  }),
  lidar_rate: (p, status) => (status === 'pass' ? {
    en: [`The LiDAR scans ${fmtHz(p.hz)} times a second, with about ${num(p.points)} points each.`],
    ja: [`LiDAR は 1 秒に ${fmtHz(p.hz)} 回スキャンし、1 回あたり約 ${num(p.points)} 点です。`],
  } : {
    en: [`The LiDAR scans ${fmtHz(p.hz)} times a second; about 10 is usual.`, 'Mapping may still work; try it.'],
    ja: [`LiDAR は 1 秒に ${fmtHz(p.hz)} 回スキャンしています（普通は 10 回くらいです）。`, 'それでも地図はできることが多いので、試してみてください。'],
  }),
  imu_rate: (p, status) => (status === 'pass' ? {
    en: [`The IMU reports ${fmtHz(p.hz)} times a second.`],
    ja: [`IMU は 1 秒に ${fmtHz(p.hz)} 回データを出しています。`],
  } : {
    en: [`The IMU reports only ${fmtHz(p.hz)} times a second, so the map may come out blurred.`,
      'If the driver allows, record the IMU at 100 Hz or more.'],
    ja: [`IMU は 1 秒に ${fmtHz(p.hz)} 回しかデータを出していないため、地図がぶれるかもしれません。`,
      'ドライバで設定できるなら、IMU を 100 Hz 以上で記録してください。'],
  }),
  timestamp_order: (p, status) => (status === 'pass' ? {
    en: ['The data is in time order.'],
    ja: ['データは時刻の順に並んでいます。'],
  } : {
    en: ['Some times go backwards, which can break the map.', 'Check that the sensors\' clocks are set correctly.'],
    ja: ['時刻が逆戻りしているデータがあり、地図が崩れることがあります。', 'センサの時計が正しく設定されているか確認してください。'],
  }),
  lidar_imu_time_offset: (p) => ({
    en: [`The LiDAR's and the IMU's clocks are ${p.seconds ? p.seconds.toFixed(1) : '?'} s apart.`,
      'Synchronize the two sensors\' clocks (for example with PTP) and record again.'],
    ja: [`LiDAR と IMU の時計が ${p.seconds ? p.seconds.toFixed(1) : '?'} 秒ずれています。`,
      '2 つのセンサの時計を合わせて（PTP など）、記録し直してください。'],
  }),
  imu_acceleration_unit: () => ({
    en: ['The IMU gives acceleration in g; it is converted automatically.'],
    ja: ['IMU の加速度は g 単位ですが、自動で変換します。'],
  }),
  lidar_imu_frames: (p) => ({
    en: [`The LiDAR ("${p.lidar}") and the IMU ("${p.imu}") have different coordinate frames; the map assumes they are mounted at the same spot.`,
      'If they are mounted apart, enter where each one sits under "Advanced" (the extrinsics).'],
    ja: [`LiDAR（"${p.lidar}"）と IMU（"${p.imu}"）の座標系が違います。地図は 2 つが同じ位置にあるものとして作ります。`,
      '離れて取り付けている場合は、「詳細設定」でそれぞれの取り付け位置（外部パラメータ）を入力してください。'],
  }),
};

export function doctorText(finding) {
  const make = DOCTOR[finding.code];
  if (!make) return { text: finding.message, next: finding.next };
  const both = make(finding.params || {}, finding.status);
  const [text, next] = both[current] || both.en;
  return { text, next: next || '' };
}
