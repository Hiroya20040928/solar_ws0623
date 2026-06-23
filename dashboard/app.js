const els = {
  speedCmd: document.getElementById('speed_cmd'),
  upperSpeedCmd: document.getElementById('upper_speed_cmd'),
  speedMeas: document.getElementById('speed_meas'),
  driveMode: document.getElementById('drive_mode'),
  throttle: document.getElementById('throttle'),
  soc: document.getElementById('soc'),
  tb: document.getElementById('tb'),
  sKm: document.getElementById('s_km'),
  battV: document.getElementById('batt_v'),
  battA: document.getElementById('batt_a'),
  packW: document.getElementById('pack_w'),
  solarW: document.getElementById('solar_w'),
  motorW: document.getElementById('motor_w'),
  ghi: document.getElementById('ghi'),
  slope: document.getElementById('slope'),
  windPlan: document.getElementById('wind_plan'),
  windObs: document.getElementById('wind_obs'),
  windFcst: document.getElementById('wind_fcst'),
  windSigma: document.getElementById('wind_sigma'),
  windLo95: document.getElementById('wind_lo95'),
  windHi95: document.getElementById('wind_hi95'),
  progressPct: document.getElementById('progress_pct'),
  nextStopDist: document.getElementById('next_stop_dist'),
  nextStopEta: document.getElementById('next_stop_eta'),
  finishDist: document.getElementById('finish_dist'),
  finishEta: document.getElementById('finish_eta'),
  vehicleGps: document.getElementById('vehicle_gps'),
  chaseGps: document.getElementById('chase_gps'),
  forecastStatus: document.getElementById('forecast_status'),
  windModelStatus: document.getElementById('wind_model_status'),
  networkStatus: document.getElementById('network_status'),
  calStatus: document.getElementById('cal_status'),
  commandStatus: document.getElementById('command_status'),
  sysDiag: document.getElementById('sys_diag'),
  mpcState: document.getElementById('mpc_state'),
  sysState: document.getElementById('sys_state'),
  clock: document.getElementById('clock'),
};

function fmt(value, digits = 1, scale = 1.0) {
  if (!Number.isFinite(value)) return '--';
  return (value * scale).toFixed(digits);
}

function fmtSoc(value) {
  if (!Number.isFinite(value)) return '--';
  const soc = value > 1.5 ? value : value * 100.0;
  return soc.toFixed(1);
}

function fmtGps(lat, lon) {
  if (!Number.isFinite(lat) || !Number.isFinite(lon)) return '--';
  return `${lat.toFixed(5)}, ${lon.toFixed(5)}`;
}

function updateClock() {
  const now = new Date();
  const hh = String(now.getHours()).padStart(2, '0');
  const mm = String(now.getMinutes()).padStart(2, '0');
  const ss = String(now.getSeconds()).padStart(2, '0');
  els.clock.textContent = `${hh}:${mm}:${ss}`;
}

function applyState(data) {
  els.speedCmd.textContent = fmt(data.speed_cmd_kmh, 1);
  els.upperSpeedCmd.textContent = fmt(data.upper_speed_cmd_kmh, 1);
  els.speedMeas.textContent = fmt(data.speed_meas_kmh, 1);
  els.driveMode.textContent = data.drive_mode || '--';
  els.throttle.textContent = fmt(data.throttle_cmd_pct, 1);
  els.soc.textContent = fmtSoc(data.soc);
  els.tb.textContent = fmt(data.Tb_C, 1);
  els.sKm.textContent = fmt(data.s_km, 1);
  els.battV.textContent = fmt(data.batt_voltage_v, 1);
  els.battA.textContent = fmt(data.batt_current_a, 1);
  els.packW.textContent = fmt(data.pack_w, 0);
  els.solarW.textContent = fmt(data.solar_w, 0);
  els.motorW.textContent = fmt(data.motor_w, 0);
  els.ghi.textContent = fmt(data.G_poa, 0);
  els.slope.textContent = fmt(data.slope_pct, 2);
  els.windPlan.textContent = fmt(data.wind_plan_ms, 2);
  els.windObs.textContent = fmt(data.wind_obs_ms, 2);
  els.windFcst.textContent = fmt(data.wind_fcst_ms, 2);
  els.windSigma.textContent = fmt(data.wind_sigma_ms, 2);
  els.windLo95.textContent = fmt(data.wind_lo95_ms, 2);
  els.windHi95.textContent = fmt(data.wind_hi95_ms, 2);
  els.progressPct.textContent = fmt(data.race_progress_pct, 1);
  els.nextStopDist.textContent = fmt(data.next_stop_dist_km, 1);
  els.nextStopEta.textContent = fmt(data.next_stop_eta_min, 0);
  els.finishDist.textContent = fmt(data.finish_dist_km, 1);
  els.finishEta.textContent = fmt(data.finish_eta_h, 1);
  els.vehicleGps.textContent = fmtGps(data.vehicle_lat, data.vehicle_lon);
  els.chaseGps.textContent = fmtGps(data.chase_lat, data.chase_lon);
  els.forecastStatus.textContent = data.forecast_status || '--';
  els.windModelStatus.textContent = data.wind_model_status || '--';
  els.networkStatus.textContent = data.network_status || '--';
  els.calStatus.textContent = data.calibration_status || '--';
  els.commandStatus.textContent = data.command_status || '--';
  els.sysDiag.textContent = data.system_diag || '--';
  els.mpcState.textContent = data.mpc_state || '--';
  els.sysState.textContent = data.system_state || '--';
}

async function fetchState() {
  try {
    const res = await fetch('/api/state', { cache: 'no-store' });
    const data = await res.json();
    applyState(data);
  } catch (_) {
  }
}

setInterval(fetchState, 250);
setInterval(updateClock, 1000);
updateClock();
