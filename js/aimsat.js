/* =================================================================
 * aimSAT - 卫星通信工程计算工具 (JavaScript 移植版)
 * 原始 C++ 代码来源: aimSat.cpp / aimSat.h
 * 所有计算逻辑与原始 Qt 程序 100% 对应
 * ================================================================= */
const aimSAT = (function() {
  'use strict';

  /* ===== Constants (对应 aimSat.h) ===== */
  var D2R = Math.PI / 180.0;
  var R2D = 180.0 / Math.PI;
  // 地球平均半径 (km) — 用于近地视距/菲涅尔等球面近似计算
  // 对于几公里到几十公里的链路，球面模型与椭球模型差异 < 0.01%
  var EARTH_RADIUS_KM = 6371.009;
  // WGS-84 椭球参数 — 用于卫星几何/坐标变换等需要高精度的场景
  var LONG_HALF_AXIS = 6378137.0;
  var F_INV_WGS84 = 298.257223563;
  var F_INV_BJ54  = 298.257222101;
  var GM_EARTH = 3.986004418e14;
  var K_BOLTZMANN = 1.38064852e-23;
  var C_LIGHT = 299792458;
  var C_LIGHT_KMS = 299792.458;
  var EARTH_ROTATION_PERIOD = 86164;

  /* ===== State ===== */
  var currentSection = 5;
  var isWGS84 = true;
  var longHalfAxisEarth = LONG_HALF_AXIS;
  var fInverse = F_INV_WGS84;
  var shortHalfAxisEarth = longHalfAxisEarth - longHalfAxisEarth / fInverse;
  var hataScene = 0;
  var oduLO = false;
  var lnbLO = false;
  var propMode = 0;
  var dopplerDir = 0;
  var snrUpdating = false;
  var _saveTimer = null; // localStorage 防抖定时器

  /* ===== Section Names ===== */
  var SEC_NAMES = [
    '轨道速查','射频速查','视距传播','天线架高',
    '对地测量','对星测量','链路预算','上下频率',
    '天线增益','信噪比','经纬度','多普勒'
  ];

  /* ===== Utility ===== */
  function $(id) { return document.getElementById(id); }
  function val(id) { return parseFloat($(id).value) || 0; }
  function setVal(id, v) { $(id).value = (isNaN(v) || !isFinite(v)) ? '' : +v.toFixed(6); }
  function vibrate(ms) { if (typeof navigator.vibrate === 'function') navigator.vibrate(ms); }

  /* ===== Input Validation ===== */
  // 检查值是否为有效有限数
  function isValidNumber(v) {
    return typeof v === 'number' && isFinite(v) && !isNaN(v);
  }

  // 检查值是否为正有限数 (>0)
  function isPositiveNumber(v) {
    return isValidNumber(v) && v > 0;
  }

  // 给输入框添加/移除错误样式
  function markInputError(id, isError) {
    var el = $(id);
    if (!el) return;
    if (isError) { el.classList.add('input-error'); }
    else el.classList.remove('input-error');
  }

  // 批量清除指定 id 数组的错误样式
  function clearInputErrors(ids) {
    ids.forEach(function(id) { markInputError(id, false); });
  }

  function setEllipsoid(wgs84) {
    if (wgs84) {
      longHalfAxisEarth = LONG_HALF_AXIS;
      fInverse = F_INV_WGS84;
    } else {
      longHalfAxisEarth = LONG_HALF_AXIS;
      fInverse = F_INV_BJ54;
    }
    shortHalfAxisEarth = longHalfAxisEarth - longHalfAxisEarth / fInverse;
  }

  /* ===== Core: Blh2Xyz (对应 aimSat.cpp:848-860) ===== */
  function blh2Xyz(lngDeg, latDeg, hMeters) {
    var L = lngDeg * D2R;
    var B = latDeg * D2R;
    var H = hMeters;
    var e = Math.sqrt(longHalfAxisEarth * longHalfAxisEarth - shortHalfAxisEarth * shortHalfAxisEarth) / longHalfAxisEarth;
    var N = longHalfAxisEarth / Math.sqrt(1 - e * e * Math.sin(B) * Math.sin(B));
    var X = (N + H) * Math.cos(B) * Math.cos(L);
    var Y = (N + H) * Math.cos(B) * Math.sin(L);
    var Z = (N * (1 - e * e) + H) * Math.sin(B);
    return [X, Y, Z];
  }

  /* ===== Core: Xyz2Blh (对应 aimSat.cpp:862-907) ===== */
  function xyz2Blh(X, Y, Z) {
    if (Z === 0) {
      var B = 0;
      var L = Math.atan2(Y, X);
      var H;
      if (Math.cos(L) === 0) {
        H = Y - longHalfAxisEarth;
      } else if (Math.sin(L) === 0) {
        H = X - longHalfAxisEarth;
      } else {
        H = Y / Math.sin(L) - longHalfAxisEarth;
      }
      L = L * R2D;

      return [L, B, H];
    }
    var e = Math.sqrt(longHalfAxisEarth * longHalfAxisEarth - shortHalfAxisEarth * shortHalfAxisEarth) / longHalfAxisEarth;
    var curB = 0;
    var N = 0;
    var calB = Math.atan2(Z, Math.sqrt(X * X + Y * Y));
    var counter = 0;
    while (Math.abs(curB - calB) * R2D > 1e-15 && counter < 25) {
      curB = calB;
      N = longHalfAxisEarth / Math.sqrt(1 - e * e * Math.sin(curB) * Math.sin(curB));
      calB = Math.atan2(Z + N * e * e * Math.sin(curB), Math.sqrt(X * X + Y * Y));
      counter++;
    }
    var L = Math.atan2(Y, X) * R2D;
    var B = curB * R2D;
    var H = Z / Math.sin(curB) - N * (1 - e * e);
    return [L, B, H];
  }

  /* ===== Module 2: Fresnel Zone ===== */
  function calcFresnel() {
    var d1 = val('d1Len');
    var d2 = val('d2Len');
    var freq = val('waveFreq');

    // 校验：距离和频率必须为正数
    var ok1 = isPositiveNumber(d1), ok2 = isPositiveNumber(d2), okF = isPositiveNumber(freq);
    markInputError('d1Len', !ok1);
    markInputError('d2Len', !ok2);
    markInputError('waveFreq', !okF);
    if (!ok1 || !ok2 || !okF) {
      setVal('fresnelLen', 0);
      setVal('fresnelLen2', 0);
      return;
    }

    var r = Math.sqrt(3e5 / freq * d1 * d2 / (d1 + d2));
    var l = (d1 + d2) / 2;
    var r2 = Math.sqrt(3e5 / freq * l * l / (l + l));
    setVal('fresnelLen', r);
    setVal('fresnelLen2', r2);
  }

  /* ===== Module 3: Antenna Height ===== */
  // 使用球面地球模型 (EARTH_RADIUS_KM * 1000) 进行视距计算
  // 原因：近地微波链路 (<100km) 球面近似足以满足工程精度，且支持
  // 折射校准因子 (k-factor) 的直接乘法修正，椭球模型反而无此便利
  function calcAntennaHeight() {
    var h1 = val('txAntHeight');
    var h2 = val('rxAntHeight');
    var index = val('refractionIndex');
    var freq = val('signalFreqSp2');

    // 校验：高度和频率非负，折射因子 > 0
    var okH1 = h1 >= 0, okH2 = h2 >= 0, okIdx = isPositiveNumber(index), okFr = freq >= 0;
    markInputError('txAntHeight', !okH1);markInputError('rxAntHeight', !okH2);markInputError('refractionIndex', !okIdx);markInputError('signalFreqSp2', !okFr);if (!okH1 || !okH2 || !okIdx || !okFr) {
      setVal('maxLosDistance', 0);
      setVal('minclearHeight', 0);
      setVal('minclearDistance', 0);
      setVal('fLosDistance', 0);
      return;
    }

    var eRadius = EARTH_RADIUS_KM * 1000;
    var maxDis = Math.sqrt(h1 * h1 + 2 * eRadius * h1) + Math.sqrt(h2 * h2 + 2 * eRadius * h2);
    setVal('maxLosDistance', index * maxDis / 1000);

    if (h1 === 0 || h2 === 0 || freq === 0) {
      setVal('minclearHeight', 0);
      setVal('minclearDistance', 0);
      setVal('fLosDistance', 0);
      return;
    }
    var d = maxDis / 2;
    var d1 = d, d2 = d;
    var maxH3 = Math.sqrt(3e2 / freq * d1 * d2 / (d1 + d2));
    maxH3 = Math.min(maxH3, h1);
    maxH3 = Math.min(maxH3, h2);
    var clearDistance = 0, clearHeight = 0, maxDisance = 0;
    var pass = false;

    for (var h = 0; h < maxH3; h += 0.01) {
      d1 = Math.sqrt(h1 * h1 - h * h + 2 * eRadius * (h1 - h));
      d2 = Math.sqrt(h2 * h2 - h * h + 2 * eRadius * (h2 - h));
      if (d1 < 100 || d2 < 100) break;
      var tmp = Math.sqrt(3e2 / freq * d1 * d2 / (d1 + d2));
      if (tmp <= h) {
        clearDistance = d1;
        maxDisance = d1 + d2;
        clearHeight = tmp;
        pass = true;
        break;
      }
    }
    if (!pass) {
      if (h1 === h2) {
        $('minclearHeight').value = '';
        $('minclearDistance').value = '';
        $('fLosDistance').value = '';
        return;
      } else if (h2 > h1) {
        maxDisance = Math.sqrt(h2 * h2 - h1 * h1 + 2 * eRadius * (h2 - h1));
        clearHeight = h1;
        clearDistance = 0;
      } else {
        maxDisance = Math.sqrt(h1 * h1 - h2 * h2 + 2 * eRadius * (h1 - h2));
        clearHeight = h2;
        clearDistance = maxDisance;
      }
    }
    setVal('minclearHeight', clearHeight);
    setVal('minclearDistance', clearDistance / 1000);
    setVal('fLosDistance', maxDisance / 1000);
  }

  /* ===== Module 4: Earth Measure ===== */
  // 球面距离用 Haversine 公式 + 球面地球模型 (EARTH_RADIUS_KM)
  // 直线距离/仰角用 WGS-84 椭球 (blh2Xyz)，兼顾精度与性能
  function calcSphericalDistance(lat1, lng1, lat2, lng2) {
    var a = lat1 * D2R, b = lat2 * D2R;
    var dLat = a - b;
    var dLng = (lng1 - lng2) * D2R;
    var rad = Math.asin(Math.sqrt(Math.pow(Math.sin(dLat / 2), 2) + Math.cos(a) * Math.cos(b) * Math.pow(Math.sin(dLng / 2), 2)));
    return 2 * rad * EARTH_RADIUS_KM;
  }

  function calcAZ_earth(lng1, lat1, lng2, lat2) {
    if (lng1 > 180) lng1 -= 360;
    if (lng2 > 180) lng2 -= 360;
    var num = Math.sin((lng2 - lng1) * D2R) * Math.cos(lat2 * D2R);
    var den = Math.cos(lat1 * D2R) * Math.sin(lat2 * D2R) - Math.sin(lat1 * D2R) * Math.cos(lat2 * D2R) * Math.cos((lng2 - lng1) * D2R);
    var x = Math.atan2(Math.abs(num), Math.abs(den));
    var result = x;
    if (lng2 > lng1) {
      if (lat2 > lat1) result = x;
      else if (lat2 < lat1) result = Math.PI - x;
      else result = Math.PI / 2;
    } else if (lng2 < lng1) {
      if (lat2 > lat1) result = 2 * Math.PI - x;
      else if (lat2 < lat1) result = Math.PI + x;
      else result = Math.PI * 3 / 2;
    } else {
      if (lat2 > lat1) result = 0;
      else if (lat2 < lat1) result = Math.PI;
    }
    return result * R2D;
  }

  function calcDirDistance(lng1, lat1, h1, lng2, lat2, h2) {
    var eX = lng1, eY = lat1, eZ = h1;
    var xyz1 = blh2Xyz(eX, eY, eZ);
    eX = xyz1[0]; eY = xyz1[1]; eZ = xyz1[2];
    var sX = lng2, sY = lat2, sZ = h2;
    var xyz2 = blh2Xyz(sX, sY, sZ);
    sX = xyz2[0]; sY = xyz2[1]; sZ = xyz2[2];
    var dX = sX - eX, dY = sY - eY, dZ = sZ - eZ;
    var ele = Math.PI / 2 - Math.acos((dX * eX + dY * eY + dZ * eZ) / Math.sqrt(eX * eX + eY * eY + eZ * eZ) / Math.sqrt(dX * dX + dY * dY + dZ * dZ));
    ele = ele * R2D;
    var dist = Math.sqrt(dX * dX + dY * dY + dZ * dZ) / 1000;
    return { dist: dist, ele: ele };
  }

  function calcEarthMeasure() {
    var aLng = val('locationAlon'), aLat = val('locationAlati'), aH = val('aHeight');
    var bLng = val('locationBlon'), bLat = val('locationBlati'), bH = val('bHeight');

    // 校验：经纬度范围和高度的合法性
    var okALng = aLng >= -180 && aLng <= 180, okBLng = bLng >= -180 && bLng <= 180;
    var okALat = aLat >= -90 && aLat <= 90, okBLat = bLat >= -90 && bLat <= 90;
    var okAH = aH >= 0, okBH = bH >= 0;
    markInputError('locationAlon', !okALng);markInputError('locationBlon', !okBLng);markInputError('locationAlati', !okALat);markInputError('locationBlati', !okBLat);markInputError('aHeight', !okAH);markInputError('bHeight', !okBH);if (!okALng || !okBLng || !okALat || !okBLat || !okAH || !okBH) {
      setVal('spDistance', 0);
      setVal('azAB', 0);
      setVal('bElevation', 0);
      setVal('abDirDistance', 0);
      setVal('distanceDly', 0);
      $('bPass').value = '';
      return;
    }

    var sphereDist = calcSphericalDistance(aLat, aLng, bLat, bLng);
    setVal('spDistance', sphereDist);
    setVal('azAB', calcAZ_earth(aLng, aLat, bLng, bLat));

    var dirRes = calcDirDistance(aLng, aLat, aH, bLng, bLat, bH);
    setVal('abDirDistance', dirRes.dist);
    setVal('bElevation', dirRes.ele);

    // LOS 判断：球面视距比较
    var maxDis = Math.sqrt(aH * aH + 2 * EARTH_RADIUS_KM * 1000 * aH) + Math.sqrt(bH * bH + 2 * EARTH_RADIUS_KM * 1000 * bH);
    var pass = true;
    if (dirRes.ele >= 0) pass = true;
    else pass = dirRes.dist <= maxDis / 1000;

    $('bPass').value = pass ? t('los_clear') : t('los_block');
    $('bPass').className = pass ? 'result-output success' : 'result-output danger';

    var dly = pass ? dirRes.dist / 3e2 : sphereDist / 3e2;
    setVal('distanceDly', dly);
  }

  /* ===== Module 5: Satellite Measure ===== */
  // 使用 WGS-84 椭球模型计算星地几何关系，因为卫星链路跨越数千公里，
  // 椭球模型提供的精度 (亚米级) 对地球站选址和链路预算有实际意义
  function calcSatellite() {
    var esLat = val('esLatitude'), esLng = val('esLongitude'), esH = val('esHeight');
    var satLat = val('satLatitude'), satLng = val('satLongitude'), satH = val('satHeight');

    // 校验：卫星高度必须为正，经纬度在有效范围，地面站高度非负
    var okSatH = isPositiveNumber(satH);
    var okEsLat = esLat >= -90 && esLat <= 90, okSatLat = satLat >= -90 && satLat <= 90;
    var okEsLng = esLng >= -180 && esLng <= 180, okSatLng = satLng >= -180 && satLng <= 180;
    var okEsH = esH >= 0;
    markInputError('satHeight', !okSatH);markInputError('esLatitude', !okEsLat);markInputError('satLatitude', !okSatLat);markInputError('esLongitude', !okEsLng);markInputError('satLongitude', !okSatLng);markInputError('esHeight', !okEsH);if (!okSatH || !okEsLat || !okSatLat || !okEsLng || !okSatLng || !okEsH) {
      $('elevation').value = '';
      $('azimuth').value = '';
      $('maxDistance').value = '';
      $('polarization').value = '';
      $('delayEdit').value = '';
      $('visualCombo').value = '';
      return;
    }

    var A = longHalfAxisEarth / 1000;
    var F = 1.0 / 297;
    var RSAT = satH + EARTH_RADIUS_KM;
    var XS = RSAT * Math.cos(satLat * D2R) * Math.cos(satLng * D2R);
    var YS = RSAT * Math.cos(satLat * D2R) * Math.sin(satLng * D2R);
    var ZS = RSAT * Math.sin(satLat * D2R);
    var EE = 2 * F - Math.pow(F, 2);
    var BETA = Math.atan((1 - EE) * Math.tan(esLat * D2R));
    var RHO = A * (1 - F) / Math.sqrt(1 - (2 - F) * F * Math.cos(esLat * D2R) * Math.cos(esLat * D2R));
    var TXS = (XS * Math.cos(esLng * D2R) + YS * Math.sin(esLng * D2R) - RHO * Math.cos(BETA)) * Math.sin(esLat * D2R) - (ZS - RHO * Math.sin(BETA)) * Math.cos(esLat * D2R);
    var TYS = -XS * Math.sin(esLng * D2R) + YS * Math.cos(esLng * D2R);
    var TZS = (XS * Math.cos(esLng * D2R) + YS * Math.sin(esLng * D2R) - RHO * Math.cos(BETA)) * Math.cos(esLat * D2R) + (ZS - RHO * Math.sin(BETA)) * Math.sin(esLat * D2R) - esH;

    var AZ = 180 - R2D * Math.atan2(TYS, TXS);
    var EL = Math.asin(TZS / Math.sqrt(TXS * TXS + TYS * TYS + TZS * TZS)) * R2D;
    setVal('azimuth', AZ);
    setVal('elevation', EL);

    if (EL > 0) {
      $('visualCombo').value = t('visible_yes');
      $('visualCombo').className = 'result-output success';
    } else {
      $('visualCombo').value = t('visible_no');
      $('visualCombo').className = 'result-output danger';
    }

    if (esLat !== 0) {
      var Polar = R2D * Math.atan(Math.sin((satLng - esLng) * D2R) / Math.tan(esLat * D2R));
      setVal('polarization', Polar);
    } else {
      $('polarization').value = '';
    }

    // 距离通过 Blh2Xyz 精确计算 (椭球模型)
    var esXYZ = blh2Xyz(esLng, esLat, esH * 1000);
    var satXYZ = blh2Xyz(satLng, satLat, satH * 1000);
    var range = Math.sqrt(Math.pow(esXYZ[0] - satXYZ[0], 2) + Math.pow(esXYZ[1] - satXYZ[1], 2) + Math.pow(esXYZ[2] - satXYZ[2], 2)) / 1000;
    setVal('maxDistance', range);
    setVal('delayEdit', range / 150);
  }

  /* ===== Module 6: Link Budget ===== */
  function hataAttenuation(model, freqMhz, Hre, Hte, distanceKm) {
    var y1 = 69.55 + 26.16 * Math.log10(freqMhz) - 13.82 * Math.log10(Hte) + (44.9 - 6.55 * Math.log10(Hte)) * Math.log10(distanceKm);
    var tempA;
    if (model === 0 || model === 2 || model === 3) {
      if (freqMhz <= 300)
        tempA = 8.29 * Math.pow(Math.log10(1.54 * Hre), 2) - 1.1;
      else
        tempA = 3.2 * Math.pow(Math.log10(11.75 * Hre), 2) - 4.97;
    }
    if (model === 1) {
      tempA = (1.11 * Math.log10(freqMhz) - 0.7) * Hre - (1.56 * Math.log10(freqMhz) - 0.8);
    }
    if (model === 2) tempA += 2 * Math.pow(Math.log10(freqMhz / 28), 2) + 5.4;
    if (model === 3) tempA += 40.98 + 4.78 * Math.pow(Math.log10(freqMhz), 2) - 18.33 * Math.log10(freqMhz);
    return y1 - tempA;
  }

  function syncPowerFromDBw() {
    var dbw = val('sendPowerDBw');
    setVal('sendPowerW', Math.pow(10, dbw / 10));
    calcLinkBudget();
  }
  function syncPowerFromW() {
    var w = val('sendPowerW');
    var ok = w > 0;
    markInputError('sendPowerW', !ok);if (!ok) return;
    setVal('sendPowerDBw', 10 * Math.log10(w));
  }

  function calcLinkBudget() {
    var dist = val('linkDistance');
    var freq = val('signalFreqBox');

    // 同步功率输入 (W -> dBW)
    syncPowerFromW();

    // 校验所有输入
    var okDist = isPositiveNumber(dist), okFreq = isPositiveNumber(freq);
    markInputError('linkDistance', !okDist);markInputError('signalFreqBox', !okFreq);if (propMode === 0) {
      if (!okDist || !okFreq) {
        setVal('pathLoss', 0); setVal('sendEIRP', 0); setVal('recvPowerDBm', 0);
        setVal('recvNoise', 0); setVal('recvPowerGT', 0); setVal('recvSNR', 0);
        return;
      }
      setVal('pathLoss', 20 * Math.log10(dist) + 20 * Math.log10(freq) + 32.45);
    } else {
      var txH = val('txAntHBox');
      var rxH = val('rxAntHBox');
      var okTxH = isPositiveNumber(txH), okRxH = isPositiveNumber(rxH);
      markInputError('txAntHBox', !okTxH);markInputError('rxAntHBox', !okRxH);if (!okDist || !okFreq || !okTxH || !okRxH) {
        setVal('pathLoss', 0); setVal('sendEIRP', 0); setVal('recvPowerDBm', 0);
        setVal('recvNoise', 0); setVal('recvPowerGT', 0); setVal('recvSNR', 0);
        return;
      }
      setVal('pathLoss', hataAttenuation(hataScene, freq, rxH, txH, dist));
    }

    var sLoss = val('sendlineLoss');
    var rLoss = val('recvLinkLoss');
    var rBw = val('recvBW');
    var okSLoss = sLoss >= 0, okRLoss = rLoss >= 0, okBw = isPositiveNumber(rBw);
    markInputError('sendlineLoss', !okSLoss);markInputError('recvLinkLoss', !okRLoss);markInputError('recvBW', !okBw);var antTemp = val('recvAntTemp');
    var okTemp = isPositiveNumber(antTemp);
    markInputError('recvAntTemp', !okTemp);if (!okSLoss || !okRLoss || !okBw || !okTemp) {
      setVal('sendEIRP', 0); setVal('recvPowerDBm', 0);
      setVal('recvNoise', 0); setVal('recvPowerGT', 0); setVal('recvSNR', 0);
      return;
    }

    var eirp = val('sendPowerDBw') - sLoss + val('sendAntGain');
    setVal('sendEIRP', eirp);

    var recvPowerDBw = eirp - val('pathLoss') + val('recvAntGain') - rLoss;
    setVal('recvPowerDBm', recvPowerDBw + 30);

    var gt = val('recvAntGain') - rLoss - 10 * Math.log10(antTemp);
    setVal('recvPowerGT', gt);
    var noise = 10 * Math.log10(K_BOLTZMANN * antTemp * rBw * 1e6) + 30;
    setVal('recvNoise', noise);
    setVal('recvSNR', val('recvPowerDBm') - noise);
  }

  /* ===== Module 7: Frequency Conversion ===== */
  function calcFreqSendToRecv() {
    var sendF = val('sendFreq');
    var oduF = val('oduFreq');
    var satF = val('satTransFreq');
    var lnbF = val('lnbFreq');

    var oduOut;
    if (!oduLO) oduOut = sendF + oduF;
    else oduOut = oduF - sendF;
    setVal('oduOutFreq', oduOut);

    var lnbIn = oduOut - satF;
    setVal('lnbInFreq', lnbIn);

    var recvF;
    if (!lnbLO) recvF = lnbIn - lnbF;
    else recvF = lnbF - lnbIn;
    setVal('recvFreq', recvF);
  }

  function calcFreqRecvToSend() {
    var recvF = val('recvFreq');
    var oduF = val('oduFreq');
    var satF = val('satTransFreq');
    var lnbF = val('lnbFreq');

    var lnbIn;
    if (!lnbLO) lnbIn = recvF + lnbF;
    else lnbIn = lnbF - recvF;
    setVal('lnbInFreq', lnbIn);

    var oduOut = lnbIn + satF;
    setVal('oduOutFreq', oduOut);

    var sendF;
    if (!oduLO) sendF = oduOut - oduF;
    else sendF = oduF - oduOut;
    setVal('sendFreq', sendF);
  }

  /* ===== Module 8: Antenna Gain ===== */
  function syncTempFromK() {
    var k = val('antTempK');
    setVal('antTempC', k - 273.15);
    calcAntennaGain();
  }
  function syncTempFromC() {
    var c = val('antTempC');
    setVal('antTempK', c + 273.15);
    calcAntennaGain();
  }

  function calcAntennaGain() {
    var freq = val('antFreq');
    var diam = val('antDiameter');
    var eta = val('antEfficiency');
    var tempK = val('antTempK');

    var okF = isPositiveNumber(freq), okD = isPositiveNumber(diam), okT = isPositiveNumber(tempK);
    var okE = eta > 0 && eta <= 1;
    markInputError('antFreq', !okF);markInputError('antDiameter', !okD);markInputError('antTempK', !okT);markInputError('antEfficiency', !okE);if (!okF || !okD || !okT || !okE) {
      setVal('antGain', 0); setVal('realApe', 0); setVal('hfbWidth', 0);
      setVal('fnbWidth', 0); setVal('noisePsd', 0); setVal('antGTval', 0);
      return;
    }
    var antGain = 10 * Math.log10(eta) + 20 * Math.log10(Math.PI * diam * freq / 3e2);
    setVal('antGain', antGain);
    setVal('realApe', eta * Math.PI * Math.pow(diam / 2, 2));
    setVal('hfbWidth', 70 * 3e2 / freq / diam);
    setVal('fnbWidth', 140 * 3e2 / freq / diam);
    // 噪声 PSD: N0(dBm/Hz) = 10*log10(k*T) + 30
setVal('noisePsd', 10 * Math.log10(tempK * K_BOLTZMANN) + 30);
    setVal('antGTval', antGain - 10 * Math.log10(tempK));
  }

  /* ===== Module 9: SNR Interconversion ===== */
  function parseCodeRate() {
    var s = $('codeRate').value.trim();
    var parts = s.split('/');
    if (parts.length === 1) {
      var v = parseInt(parts[0], 10);
      if (v > 0 && v < 1) return v;
    } else if (parts.length === 2) {
      var a = parseInt(parts[0], 10), b = parseInt(parts[1], 10);
      if (a > 0 && b > 0 && a < b && !isNaN(a) && !isNaN(b)) return a / b;
    }
    return -1;
  }

  function updateSNRChain(source) {
    if (snrUpdating) return;
    snrUpdating = true;

    var bw = val('snrBW');
    var M = val('modCnt');
    var cr = parseCodeRate();

    // 校验：M > 0，bw > 0，内码码率合法
    var okM = isPositiveNumber(M), okBw = isPositiveNumber(bw), okCr = cr >= 0;
    markInputError('modCnt', !okM);markInputError('snrBW', !okBw);markInputError('codeRate', !okCr);if (!okM || !okBw || !okCr) {
      setVal('cnrBox', 0); setVal('snrBox', 0); setVal('esNoBox', 0);
      setVal('ebNoBox', 0); setVal('ebNoBox2', 0);
      setVal('evm1Box', 0); setVal('evmDbBox', 0);
      snrUpdating = false;
      return;
    }

    try {
      switch (source) {
        case 'cnr': {
          var cnr = val('cnrBox');
          var snr = 10 * Math.log10(Math.pow(10, cnr / 10) - 1);
          setVal('snrBox', snr);
          fromSNR(snr, bw, M, cr);
          break;
        }
        case 'snr': {
          var snr = val('snrBox');
          setVal('cnrBox', 10 * Math.log10(Math.pow(10, snr / 10) + 1));
          fromSNR(snr, bw, M, cr);
          break;
        }
        case 'esno': {
          var esno = val('esNoBox');
          var snr = esno + 10 * Math.log10(bw);
          setVal('snrBox', snr);
          setVal('cnrBox', 10 * Math.log10(Math.pow(10, snr / 10) + 1));
          fromEsNo(esno, M, cr);
          fromSNR(snr, bw, M, cr);
          break;
        }
        case 'ebno1': {
          var ebno1 = val('ebNoBox');
          var esno = ebno1 + 10 * Math.log10(M);
          setVal('esNoBox', esno);
          var snr = esno + 10 * Math.log10(bw);
          setVal('snrBox', snr);
          setVal('cnrBox', 10 * Math.log10(Math.pow(10, snr / 10) + 1));
          if (cr > 0) setVal('ebNoBox2', ebno1 - 10 * Math.log10(cr));
          else setVal('ebNoBox2', -10000);
          fromSNR(snr, bw, M, cr);
          break;
        }
        case 'ebno2': {
          var ebno2 = val('ebNoBox2');
          var ebno1;
          if (cr > 0) ebno1 = ebno2 + 10 * Math.log10(cr);
          else ebno1 = -10000;
          setVal('ebNoBox', ebno1);
          var esno = ebno1 + 10 * Math.log10(M);
          setVal('esNoBox', esno);
          var snr = esno + 10 * Math.log10(bw);
          setVal('snrBox', snr);
          setVal('cnrBox', 10 * Math.log10(Math.pow(10, snr / 10) + 1));
          fromSNR(snr, bw, M, cr);
          break;
        }
        case 'evmpct': {
          var evm = val('evm1Box');
          if (evm === 100 || evm === 0) { snrUpdating = false; return; }
          var snr = -20 * Math.log10(evm / 100);
          setVal('snrBox', snr);
          setVal('cnrBox', 10 * Math.log10(Math.pow(10, snr / 10) + 1));
          setVal('evmDbBox', 20 * Math.log10(evm / 100));
          fromSNR(snr, bw, M, cr);
          break;
        }
        case 'evmdb': {
          var evmDb = val('evmDbBox');
          if (evmDb === 0 || evmDb === -1000) { snrUpdating = false; return; }
          var evm = Math.pow(10, evmDb / 20) * 100;
          setVal('evm1Box', evm);
          var snr = -20 * Math.log10(evm / 100);
          setVal('snrBox', snr);
          setVal('cnrBox', 10 * Math.log10(Math.pow(10, snr / 10) + 1));
          fromSNR(snr, bw, M, cr);
          break;
        }
        default:
          fromSNR(val('snrBox'), bw, M, cr);
          break;
      }
    } finally {
      snrUpdating = false;
    }
  }

  function fromSNR(snr, bw, M, cr) {
    var esno = snr - 10 * Math.log10(bw);
    setVal('esNoBox', esno);
    fromEsNo(esno, M, cr);
    setVal('evm1Box', Math.min(Math.sqrt(1 / Math.pow(10, snr / 10)) * 100, 100));
    setVal('evmDbBox', 20 * Math.log10(Math.sqrt(1 / Math.pow(10, snr / 10))));
  }

  function fromEsNo(esno, M, cr) {
    var ebno1 = esno - 10 * Math.log10(M);
    setVal('ebNoBox', ebno1);
    if (cr > 0) setVal('ebNoBox2', ebno1 - 10 * Math.log10(cr));
    else setVal('ebNoBox2', -10000);
  }

  /* ===== Module 10: Coordinates ===== */
  function calcDegreeToDMS() {
    var degrees = val('locationEdit');
    var d = Math.floor(degrees);
    var min = (degrees - d) * 60;
    var m = Math.floor(min);
    var sec = (min - m) * 60;
    $('degreeEdit').value = d;
    $('minEdit').value = m;
    setVal('secEdit', sec);
  }

  function calcDMSToDegree() {
    var d = val('degreeEdit');
    var m = val('minEdit');
    var s = val('secEdit');
    // 校验：分 [0,60)，秒 [0,60)
    var okM = m >= 0 && m < 60, okS = s >= 0 && s < 60;
    markInputError('minEdit', !okM);markInputError('secEdit', !okS);if (!okM || !okS) {
      setVal('locationEdit', 0);
      return;
    }
    setVal('locationEdit', d + m / 60 + s / 3600);
  }

  function calcBLHtoXYZ() {
    var lng = val('longEdit');
    var lat = val('latiEdit');
    var h = val('heightEdit') * 1000;
    // 校验：纬度和经度范围，高度非负
    var okLat = lat >= -90 && lat <= 90, okLng = lng >= -180 && lng <= 180, okH = h >= 0;
    markInputError('latiEdit', !okLat);markInputError('longEdit', !okLng);markInputError('heightEdit', !okH);if (!okLat || !okLng) {
      setVal('xEdit', 0); setVal('yEdit', 0); setVal('zEdit', 0);
      return;
    }

    var xyz = blh2Xyz(lng, lat, h);
    setVal('xEdit', xyz[0] / 1000);
    setVal('yEdit', xyz[1] / 1000);
    setVal('zEdit', xyz[2] / 1000);
  }

  function calcXYZtoBLH() {
    var x = val('xEdit') * 1000;
    var y = val('yEdit') * 1000;
    var z = val('zEdit') * 1000;
    var blh = xyz2Blh(x, y, z);
    setVal('longEdit', blh[0]);
    setVal('latiEdit', blh[1]);
    setVal('heightEdit', blh[2] / 1000);
  }

  /* ===== Module 11: Doppler ===== */
  function calcDoppler() {
    var lati = val('doppLerd') * D2R;
    var h = val('orbitHeight') * 1e3;
    var freq = val('signalFreqd');
    var radius = EARTH_RADIUS_KM * 1000;

    // 校验：轨道高度和频率必须 > 0，纬度在有效范围
    var doppLatDeg = val('doppLerd');
    var okH = isPositiveNumber(h / 1e3), okF = isPositiveNumber(freq);
    var okLat = doppLatDeg >= -90 && doppLatDeg <= 90;
    markInputError('orbitHeight', !okH);markInputError('signalFreqd', !okF);markInputError('doppLerd', !okLat);if (!okH || !okF || !okLat) {
      setVal('orbitVeo', 0);
      setVal('orbitPeriod', 0);
      setVal('dopplerFreq', 0);
      return;
    }

    // 防止 sqrt(负数)：轨道高度不能导致 r < 0
    if (h + radius <= 0) return;

    var orbitVeo = Math.sqrt(GM_EARTH / (h + radius));
    setVal('orbitVeo', orbitVeo);

    var periodTime = 2 * Math.PI * (h + radius) / orbitVeo;
    setVal('orbitPeriod', periodTime / 3600);

    var veoW1 = 2 * Math.PI / periodTime;
    var veoW2 = Math.cos(lati) * 2 * Math.PI / EARTH_ROTATION_PERIOD;
    var theta = 2 * Math.acos(radius / (radius + h));
    var dopplerFreq;

    if (dopplerDir === 0) {
      var veo2 = (veoW1 > veoW2 ? veoW1 : veoW2) * 1e6 * radius;
      dopplerFreq = freq * veo2 / 3e8;
    } else {
      var veo2 = Math.abs(veoW1 + veoW2) * 1e6 * radius;
      dopplerFreq = freq * veo2 / 3e8;
    }
    setVal('dopplerFreq', Math.abs(dopplerFreq) / 1e3);
  }

  /* ===== GPS ===== */
  function readGPS(lngId, latId) {
    // 浏览器安全上下文检测：file:// 或 http:// 下 geolocation 被屏蔽
    if (!window.isSecureContext && typeof cordova === 'undefined') {
      alert(t('gps_insecure'));
      return;
    }
    if (typeof navigator.geolocation !== 'undefined') {
      navigator.geolocation.getCurrentPosition(
        function(pos) {
          setVal(lngId, pos.coords.longitude);
          setVal(latId, pos.coords.latitude);
          if (currentSection === 5) calcSatellite();
          else if (currentSection === 4) calcEarthMeasure();
          hideGPSHint();
          vibrate(10);
        },
        function(err) {
          if (err.code === 1) alert(t('gps_denied'));
          else alert(t('gps_unavailable'));
        },
        { enableHighAccuracy: true, timeout: 15000, maximumAge: 60000 }
      );
    } else {
      alert(t('gps_unsupported'));
    }
  }

  /* 启动时自动申请定位权限（静默，不弹错误提示） */
  function requestLocationPermission() {
    if (typeof navigator.geolocation !== 'undefined') {
      navigator.geolocation.getCurrentPosition(
        function() { /* 权限已获取，无需额外操作 */ },
        function() { /* 用户拒绝或超时，静默处理 */ },
        { timeout: 5000, maximumAge: 300000 }
      );
    }
  }

  /* ===== Navigation ===== */
  function switchSection(idx) {
    document.querySelectorAll('.section-container').forEach(function(s) { s.classList.remove('active'); });
    var sec = document.getElementById('sec' + idx);
    if (sec) sec.classList.add('active');
    currentSection = idx;
    localStorage.setItem('aimsat_section', idx);

    // 使用 i18n key 映射 subtitle（对应 drawer_* 键）
    var SUBTITLE_KEYS = ['drawer_orbit','drawer_rf','drawer_los','drawer_height','drawer_earth','drawer_sat','drawer_link','drawer_freq','drawer_gain','drawer_snr','drawer_coord','drawer_doppler'];
    $('topSubtitle').textContent = t(SUBTITLE_KEYS[idx] || 'drawer_sat');
    $('contentArea').scrollTop = 0;

    document.querySelectorAll('#bottomBar button').forEach(function(b) { b.classList.remove('active'); });
    var tab = document.getElementById('tab' + idx);
    if (tab) tab.classList.add('active');
    else $('tabMore').classList.add('active');

    document.querySelectorAll('#drawerList li').forEach(function(li) { li.classList.remove('active'); });
    var drawerLi = document.querySelector('#drawerList li[data-idx="' + idx + '"]');
    if (drawerLi) drawerLi.classList.add('active');

    closeDrawer();
    vibrate(15);

    triggerCalcForSection(idx);
    setTimeout(function() { triggerCalcForSection(idx); }, 100);
  }

  function triggerCalcForSection(idx) {
    if (idx === 2) calcFresnel();
    else if (idx === 3) calcAntennaHeight();
    else if (idx === 4) calcEarthMeasure();
    else if (idx === 5) calcSatellite();
    else if (idx === 8) calcAntennaGain();
    else if (idx === 9) updateSNRChain('esno');
    else if (idx === 10) calcBLHtoXYZ();
    else if (idx === 11) calcDoppler();
  }

  function openDrawer() {
    $('drawerOverlay').classList.add('open');
    $('drawerNav').classList.add('open');
    vibrate(10);
  }

  function closeDrawer() {
    $('drawerOverlay').classList.remove('open');
    $('drawerNav').classList.remove('open');
  }

  /* ===== UI Selection Functions ===== */
  function selectMode(mode) {
    propMode = mode;
    if (mode === 0) {
      $('mode1').classList.add('selected');
      $('mode2').classList.remove('selected');
      $('hataSection').classList.remove('visible');
    } else {
      $('mode1').classList.remove('selected');
      $('mode2').classList.add('selected');
      $('hataSection').classList.add('visible');
    }
    calcLinkBudget();
  }

  function selectHataScene(scene) {
    hataScene = scene;
    var ids = ['senCombo1','senCombo2','senCombo3','senCombo4'];
    ids.forEach(function(id, i) {
      $(id).classList.toggle('selected', i === scene);
    });
    calcLinkBudget();
  }

  function toggleODULO() {
    oduLO = !oduLO;
    if ($('oduHi')) $('oduHi').classList.toggle('selected', oduLO);
  }

  function toggleLNBLO() {
    lnbLO = !lnbLO;
    if ($('lnbHi')) $('lnbHi').classList.toggle('selected', lnbLO);
  }

  function selectODULO(mode) {
    oduLO = (mode === 1);
    if ($('oduLo')) $('oduLo').classList.toggle('selected', mode === 0);
    if ($('oduHi')) $('oduHi').classList.toggle('selected', oduLO);
  }

  function selectLNBLO(mode) {
    lnbLO = (mode === 1);
    if ($('lnbLo')) $('lnbLo').classList.toggle('selected', mode === 0);
    if ($('lnbHi')) $('lnbHi').classList.toggle('selected', lnbLO);
  }

  function selectEllipsoid(mode) {
    isWGS84 = (mode === 0);
    setEllipsoid(isWGS84);
    $('axisWGS84').classList.toggle('selected', isWGS84);
    $('axisBJ54').classList.toggle('selected', !isWGS84);
    calcBLHtoXYZ();
  }

  function selectDopplerDir(dir) {
    dopplerDir = dir;
    $('dirPrograde').classList.toggle('selected', dir === 0);
    $('dirRetrograde').classList.toggle('selected', dir === 1);
    calcDoppler();
  }

  /* ===== Input Persistence (localStorage) ===== */
  // 收集所有可编辑输入框的值
  function _collectInputData() {
    var inputs = document.querySelectorAll('input[type="number"]');
    var data = {};
    inputs.forEach(function(inp) {
      if (inp.id && !inp.readOnly) data[inp.id] = inp.value;
    });
    return data;
  }

  // 立即保存（页面卸载时调用）
  function saveInputsNow() {
    try {
      localStorage.setItem('aimsat_inputs', JSON.stringify(_collectInputData()));
    } catch(e) {}
  }

  // 防抖保存（输入时调用，500ms 静默后才写入）
  function saveInputsDebounced() {
    if (_saveTimer) clearTimeout(_saveTimer);
    _saveTimer = setTimeout(saveInputsNow, 500);
  }

  function loadInputs() {
    try {
      var raw = localStorage.getItem('aimsat_inputs');
      if (raw) {
        var data = JSON.parse(raw);
        Object.keys(data).forEach(function(key) {
          var el = $(key);
          if (el && !el.readOnly) el.value = data[key];
        });
      }
    } catch(e) {}
  }

  /* ===== Global Event Bindings ===== */
  function bindEvents() {
    // 输入变化时防抖保存
    document.addEventListener('input', function(e) {
      if (e.target.tagName === 'INPUT' && e.target.id && !e.target.readOnly) {
        saveInputsDebounced();
      }
    });

    // 页面隐藏/卸载时立即保存（App 切后台、关闭时）
    document.addEventListener('pagehide', saveInputsNow);
    document.addEventListener('beforeunload', saveInputsNow);
    // Cordova pause 事件
    document.addEventListener('pause', saveInputsNow, false);

    // 遮罩层点击关闭抽屉
    $('drawerOverlay').addEventListener('click', closeDrawer);

    // 抽屉内部点击不冒泡
    $('drawerNav').addEventListener('click', function(e) { e.stopPropagation(); });

    // 键盘 Escape 关闭抽屉
    document.addEventListener('keydown', function(e) {
      if (e.key === 'Escape') closeDrawer();
    });

    // 内码码率实时校验
    $('codeRate').addEventListener('input', function() {
      var s = this.value.trim();
      var valid = /^[1-9]\d*\/[1-9]\d*$/.test(s);
      if (valid) {
        var parts = s.split('/');
        var a = parseInt(parts[0], 10), b = parseInt(parts[1], 10);
        valid = a < b;
      }
      markInputError('codeRate', !valid);});
  }

  /* ===== Settings: i18n Dictionary (中英文) ===== */
  var I18N = {
    'zh': {
      'app_title': 'aimSAT - 卫星通信工程计算',
      'drawer_header': '功能导航',
      'drawer_sat': '对星测量', 'drawer_earth': '对地测量', 'drawer_link': '链路预算',
      'drawer_los': '视距传播', 'drawer_height': '天线架高', 'drawer_freq': '上下频率',
      'drawer_gain': '天线增益', 'drawer_snr': '信噪比', 'drawer_coord': '经纬度',
      'drawer_doppler': '多普勒', 'drawer_orbit': '轨道速查', 'drawer_rf': '射频速查',
      'tab_sat': '对星测量', 'tab_earth': '对地测量', 'tab_link': '链路预算', 'tab_more': '更多',
      'sec0_title': '轨道速查', 'sec0_desc': '地球平均半径：6371km  |  GEO轨道高度：35786km',
	      'th_orbit_type': '轨道类型', 'th_alt_range': '高度范围', 'th_period': '周期', 'th_coverage': '覆盖范围', 'th_usage': '典型用途',
	      'cov_local': '局部', 'cov_regional': '区域', 'cov_fixed': '固定区域', 'cov_high_lat': '高纬',
	      'usage_leo': '遥感、通信星座', 'usage_meo': '导航（GPS/北斗）', 'usage_geo': '广播、通信', 'usage_heo': '极地通信', 'orbit_apogee': '远地点>35786',
	      'period_varies': '变化',
      'sec1_title': '射频速查', 'sec1_desc': '自由空间损耗：FSPL(dB) = 20log₁₀(d) + 20log₁₀(f) + 32.45（d:km, f:MHz）',
	      'th_band': '波段', 'th_freq_range': '频率范围', 'th_wavelength': '波长', 'th_usage_rf': '典型用途',
	      'rf_vhf': '广播、海事通信', 'rf_uhf': '电视、手机、卫星',
	      'rf_l': 'GPS、卫星通信', 'rf_s': '雷达、WiFi', 'rf_c': '卫星下行',
	      'rf_x': '军事卫星、雷达', 'rf_ku': 'DBS卫星电视', 'rf_k': '卫星通信', 'rf_ka': '高通量卫星',
      'sec2_title': '视距传播 - 菲涅尔区计算', 'sec2_input': '输入参数', 'sec2_result': '计算结果',
      'sec2_desc': '说明：菲涅尔区是无线电波传播的椭球区域。为保证自由空间传播，该区域内不应有障碍物。通常满足 80% 的第一菲涅尔区半径即可。',
      'sec3_title': '天线架高',
      'sec3_desc': '菲涅尔通视距离：不考虑大气折射时，无线电波以自由空间模型传输的最远距离。<br>极限通视距离：不考虑菲涅尔区时，受大气折射影响，无线电波视距传输的最远距离。<br>折射因子为1时表示大气无折射。',
      'sec4_title': '对地测量', 'sec4_posA': '观察者', 'sec4_posB': '目标',
      'sec5_title': '对星测量', 'sec5_station': '观察者', 'sec5_sat': '卫星',
	      'hint_geo_alt': 'GEO高度=35786km',
      'sec6_title': '链路预算', 'sec6_tx': '📤 发射', 'sec6_prop': '📡 传播', 'sec6_rx': '📥 接收',
      'sec6_btn': '🔢 计算链路预算',
      'sec7_title': '上下频率变换', 'sec7_input': '参数输入', 'sec7_result': '中间结果',
      'sec7_send2recv': '发送→接收', 'sec7_recv2send': '接收→发送', 'sec7_desc': '1.设置发射频率，点击发送→接收，计算接收频率<br>2.设置接收频率，点击接收→发送，计算发射频率',
      'sec8_title': '抛物面天线增益',
      'sec8_desc': '噪声温度 = (1-a)·To + a·Te<br>a：天线系统传输效率（馈源、传输线的衰减引起的传输损失）<br>To：天馈系统本身噪声温度，常温条件为 290K<br>Te：天线等效噪声温度 = 天空噪声 + 地面噪声 + 插入网络损耗噪声',
      'sec9_title': '信噪比换算', 'sec9_mod': '调制参数', 'sec9_sig': '信号质量参数（以SNR为基准联动更新）',
      'sec10_title': '经纬度坐标变换', 'sec10_dms': '度分秒 ↔ 十进制', 'sec10_blh': 'BLH ↔ XYZ 坐标变换',
      'sec11_title': '近圆轨道多普勒',
      'sec11_desc': '最大多普勒频移需满足两个条件：1.卫星轨道经过观察者天顶，频移在可视区边缘时达到最大值，进入可视区为正频率，离开可视区为负频率。2.顺行时，卫星轨道与地球自转方向接近垂直时出现；逆行时，卫星轨道与地球自转方向平行时出现。',
      'label_freq': '工作频率', 'label_d1': '距离 d1', 'label_d2': '距离 d2',
      'label_h1': '发射天线高度 h1', 'label_h2': '接收天线高度 h2',
      'label_index': '折射校准因子', 'label_lng': '经度', 'label_lat': '纬度', 'label_height': '海拔高度',
      'label_power_dbw': '发射功率', 'label_power_w': '发射功率',
      'label_loss': '插入损耗', 'label_gain': '天线增益', 'label_eirp': 'EIRP',
      'label_dist': '传输距离', 'label_pathloss': '路径衰减',
      'label_noise_temp': '噪声温度', 'label_bw': '信号带宽',
      'label_rx_power': '接收功率', 'label_noise': '噪声功率', 'label_gt': 'G/T 值', 'label_snr': 'SNR',
      'label_tx_h': 'TX天线高度', 'label_rx_h': 'RX天线高度',
      'label_send_freq': '发射频率', 'label_buc': 'BUC频率',
      'label_sat_trans': '星转差', 'label_lnb': 'LNB频率', 'label_recv_freq': '接收频率',
      'label_odu_out': 'BUC输出频率', 'label_lnb_in': 'LNB输入频率',
      'label_diam': '天线直径', 'label_eff': '天线效率',
      'label_ant_gain': '天线增益', 'label_ape': '有效孔径',
      'label_3db': '3dB 波束宽度', 'label_fnb': '第一零点波束<br>宽度', 'label_psd': '噪声PSD',
      'label_mod': '调制阶数 M', 'label_code': '内码码率', 'label_demod_bw': '调制速率/解调带宽',
      'label_cnr': '(C+N)/N', 'label_ebno1': 'Eb/No₁', 'label_ebno2': 'Eb/No₂',
      'label_evm_pct': 'EVM', 'label_evm_db': 'EVM',
      'label_decimal': '十进制', 'label_deg': '度', 'label_min': '分', 'label_sec': '秒',
      'label_x': 'X', 'label_y': 'Y', 'label_z': 'Z',
      'label_long': '经度 L', 'label_lat_b': '纬度 B', 'label_h': '高度 H',
      'label_orbit_h': '轨道高度', 'label_ground_lat': '观察者纬度',
      'label_vel': '轨道速度', 'label_period': '轨道周期',
      'label_doppler': '最大多普勒<br>频移', 'label_visible': '最大可视时间',
      'unit_km': 'km', 'unit_m': 'm', 'unit_mhz': 'MHz', 'unit_dB': 'dB',
      'unit_dBW': 'dBW', 'unit_W': 'W', 'unit_dBi': 'dBi', 'unit_dBm': 'dBm',
      'unit_K': 'K', 'unit_deg': '°', 'unit_degE': '°E', 'unit_degN': '°N',
      'unit_ms': 'ms', 'unit_m2': 'm²', 'unit_dBK': 'dB/K', 'unit_dBmHz': 'dBm/Hz',
      'unit_h': 'h', 'unit_kHz': 'kHz', 'unit_ms2': 'm/s',
      'unit_bpsk': 'BPSK=1', 'unit_code': '如 1/2', 'unit_01': '0~1', 'unit_c': '°C',
      'label_b_ele': '仰角', 'label_b_az': '方位角',
      'label_sp_dist': '球面距离', 'label_dir_dist': '直线距离',
      'label_delay': '传输时延', 'label_los': '通视状态',
      'label_el': '仰角', 'label_az': '方位角',
      'label_range': '星地距离', 'label_polar': '极化角',
      'label_rt_delay': '往返时延', 'label_sat_state': '卫星状态',
      'label_r1': '第一菲涅尔区<br>半径 r', 'label_r2': '最大菲涅尔区<br>半径',
      'label_max_los': '极限通视距离', 'label_f_los': '菲涅尔通视<br>距离',
      'label_clear_d': '净空点距离 d1', 'label_clear_h': '净空点高度 r',
      'visible_yes': '处于可视区', 'visible_no': '离开可视区',
      'los_clear': '通视', 'los_block': '阻挡',
      'radio_free': '自由空间', 'radio_hata': 'Hata模型',
      'radio_big_city': '大城市', 'radio_small_city': '中小城市', 'radio_suburb': '郊区', 'radio_rural': '农村',
      'radio_low_lo': '低本振', 'radio_high_lo': '高本振',
      'radio_wgs84': 'WGS84坐标系', 'radio_bj54': '中国大地坐标系',
      'radio_prograde': '顺行轨道', 'radio_retrograde': '逆行轨道',
      'gps_title': 'GPS定位', 'gps_denied': '定位权限被拒绝，请在系统设置中开启定位权限。', 'gps_hint': '请开启定位权限', 'gps_label': '获取位置', 'gps_insecure': '浏览器不支持GPS定位，请使用HTTPS或安装APP。', 'gps_unavailable': 'GPS信号不可用，请检查设备定位服务。', 'gps_unsupported': '此设备不支持GPS定位。',
      'settings': '设置', 'settings_lang': '语言', 'settings_theme': '主题',
      'settings_about': '作者：LiML', 'settings_title': '系统设置', 'settings_close': '关闭',
      'settings_fontsize': '字体大小',
      'lang_zh': '中文', 'lang_en': 'English',
      'theme_dark': '暗色', 'theme_light': '亮色',
      'font_small': '小', 'font_medium': '中', 'font_large': '大',
      'about_title': '关于 aimSAT',
      'about_version': '版本：V5.0',
      'about_author': '作者：LiML',
      'about_email': '邮箱：^_^',
      'about_close': '关闭',
      'orbital_speed_note': '轨道速度：v = √(GM/r)，GM = 3.986×10¹⁴ m³/s²',
      'orbital_period_note': '轨道周期：T = 2πr/v',
      'geo_condition_note': 'GEO条件：轨道周期 = 地球自转周期(23h56m4s)'
    },
    'en': {
      'app_title': 'aimSAT - Satellite Comm Engineering',
      'drawer_header': 'Navigation',
      'drawer_sat': 'Satellite Pointing', 'drawer_earth': 'Earth Measurement', 'drawer_link': 'Link Budget',
      'drawer_los': 'Line of Sight', 'drawer_height': 'Antenna Height', 'drawer_freq': 'Frequency Conv',
      'drawer_gain': 'Antenna Gain', 'drawer_snr': 'SNR Chain', 'drawer_coord': 'Coordinates',
      'drawer_doppler': 'Doppler Shift', 'drawer_orbit': 'Orbit Reference', 'drawer_rf': 'RF Reference',
      'tab_sat': 'Sat Point', 'tab_earth': 'Earth Meas', 'tab_link': 'Link Budget', 'tab_more': 'More',
      'sec0_title': 'Orbit Reference', 'sec0_desc': 'Mean Earth Radius：6371km  |  GEO Altitude：35786km',
	      'th_orbit_type': 'Orbit Type', 'th_alt_range': 'Altitude Range', 'th_period': 'Period', 'th_coverage': 'Coverage', 'th_usage': 'Typical Use',
	      'cov_local': 'Local', 'cov_regional': 'Regional', 'cov_fixed': 'Fixed Region', 'cov_high_lat': 'High Latitude',
	      'usage_leo': 'Remote Sens, Comm', 'usage_meo': 'Navigation (GPS/BDS)', 'usage_geo': 'Broadcast, Comm', 'usage_heo': 'Polar Comm', 'orbit_apogee': 'Apogee>35786',
	      'period_varies': 'Varies',
      'sec1_title': 'RF Reference', 'sec1_desc': 'Free Space Path Loss：FSPL(dB) = 20log₁₀(d) + 20log₁₀(f) + 32.45 (d:km, f:MHz)',
	      'th_band': 'Band', 'th_freq_range': 'Frequency Range', 'th_wavelength': 'Wavelength', 'th_usage_rf': 'Typical Use',
	      'rf_vhf': 'Broadcast, Maritime', 'rf_uhf': 'TV, Mobile, Satellite',
	      'rf_l': 'GPS, Satellite Comm', 'rf_s': 'Radar, WiFi', 'rf_c': 'Satellite Downlink',
	      'rf_x': 'Military Satellite, Radar', 'rf_ku': 'DBS Satellite TV', 'rf_k': 'Satellite Comm', 'rf_ka': 'HTS Satellite',
      'sec2_title': 'Line of Sight - Fresnel Zone', 'sec2_input': 'Input Parameters', 'sec2_result': 'Results',
      'sec2_desc': 'Note: The Fresnel zone is an ellipsoidal region around the LOS path. For free-space propagation, this zone should be clear of obstacles. Typically, 80% of the 1st Fresnel zone radius is sufficient.',
      'sec3_title': 'Antenna Height',
      'sec3_desc': 'Fresnel LOS Distance: The maximum distance radio waves can travel under the free-space model, without considering atmospheric refraction.<br>Max LOS Distance: The maximum line-of-sight distance affected by atmospheric refraction, without considering the Fresnel zone.<br>A refraction factor of 1 means no atmospheric refraction.',
      'sec4_title': 'Earth Measurement', 'sec4_posA': 'Observer', 'sec4_posB': 'Target',
      'sec5_title': 'Satellite Pointing', 'sec5_station': 'Observer', 'sec5_sat': 'Satellite',
	      'hint_geo_alt': 'GEO Altitude=35786km',
      'sec6_title': 'Link Budget', 'sec6_tx': '📤 Transmit', 'sec6_prop': '📡 Propagation', 'sec6_rx': '📥 Receive',
      'sec6_btn': '🔢 Calculate Link Budget',
      'sec7_title': 'Frequency Conversion', 'sec7_input': 'Input Parameters', 'sec7_result': 'Intermediate Results',
      'sec7_send2recv': 'Send→Receive', 'sec7_recv2send': 'Receive→Send', 'sec7_desc': '1.Set TX frequency, click Send→Receive to calculate RX frequency<br>2.Set RX frequency, click Receive→Send to calculate TX frequency',
      'sec8_title': 'Parabolic Antenna Gain',
      'sec8_desc': 'Noise Temp = (1-a)·To + a·Te<br>a: antenna system transmission efficiency (loss from feed line &amp; transmission line attenuation)<br>To: feed system noise temperature, 290K at room temperature<br>Te: antenna equivalent noise temp = sky noise + ground noise + insertion loss noise',
      'sec9_title': 'SNR Interconversion', 'sec9_mod': 'Modulation Parameters', 'sec9_sig': 'Signal Quality (Linked to SNR)',
      'sec10_title': 'Coordinate Transformation', 'sec10_dms': 'DMS ↔ Decimal', 'sec10_blh': 'BLH ↔ XYZ Transformation',
      'sec11_title': 'Near-Circular Orbit Doppler',
      'sec11_desc': 'Max Doppler shift requires two conditions: 1. Satellite orbit passes the observer zenith, maximum shift occurs at the visibility edge, positive when entering, negative when leaving. 2. Prograde: occurs when satellite orbit is nearly perpendicular to Earth rotation; Retrograde: occurs when parallel to Earth rotation.',
      'label_freq': 'Frequency', 'label_d1': 'Distance d1', 'label_d2': 'Distance d2',
      'label_h1': 'TX Ant Height h1', 'label_h2': 'RX Ant Height h2',
      'label_index': 'Refraction Factor', 'label_lng': 'Longitude', 'label_lat': 'Latitude', 'label_height': 'Altitude',
      'label_power_dbw': 'TX Power', 'label_power_w': 'TX Power',
      'label_loss': 'Insertion Loss', 'label_gain': 'Antenna Gain', 'label_eirp': 'EIRP',
      'label_dist': 'Distance', 'label_pathloss': 'Path Loss',
      'label_noise_temp': 'Noise Temp', 'label_bw': 'Bandwidth',
      'label_rx_power': 'RX Power', 'label_noise': 'Noise Power', 'label_gt': 'G/T Value', 'label_snr': 'SNR',
      'label_tx_h': 'TX Ant Height', 'label_rx_h': 'RX Ant Height',
      'label_send_freq': 'TX Frequency', 'label_buc': 'BUC Freq',
      'label_sat_trans': 'Sat Translation', 'label_lnb': 'LNB Freq', 'label_recv_freq': 'RX Frequency',
      'label_odu_out': 'BUC Output Freq', 'label_lnb_in': 'LNB Input<br>Freq',
      'label_diam': 'Antenna Diameter', 'label_eff': 'Efficiency',
      'label_ant_gain': 'Antenna Gain', 'label_ape': 'Effective Aperture',
      'label_3db': '3dB Beamwidth', 'label_fnb': 'First Null Beamwidth', 'label_psd': 'Noise PSD',
      'label_mod': 'Mod Order M', 'label_code': 'Code Rate', 'label_demod_bw': 'Symbol Rate/Demod BW',
      'label_cnr': '(C+N)/N', 'label_ebno1': 'Eb/No₁', 'label_ebno2': 'Eb/No₂',
      'label_evm_pct': 'EVM', 'label_evm_db': 'EVM',
      'label_decimal': 'Decimal', 'label_deg': 'Degrees', 'label_min': 'Minutes', 'label_sec': 'Seconds',
      'label_x': 'X', 'label_y': 'Y', 'label_z': 'Z',
      'label_long': 'Longitude L', 'label_lat_b': 'Latitude B', 'label_h': 'Height H',
      'label_orbit_h': 'Orbit Height', 'label_ground_lat': 'Observer Latitude',
      'label_vel': 'Orbit Velocity', 'label_period': 'Orbit Period',
      'label_doppler': 'Max Doppler<br>Shift', 'label_visible': 'Max Visibility',
      'unit_km': 'km', 'unit_m': 'm', 'unit_mhz': 'MHz', 'unit_dB': 'dB',
      'unit_dBW': 'dBW', 'unit_W': 'W', 'unit_dBi': 'dBi', 'unit_dBm': 'dBm',
      'unit_K': 'K', 'unit_deg': '°', 'unit_degE': '°E', 'unit_degN': '°N',
      'unit_ms': 'ms', 'unit_m2': 'm²', 'unit_dBK': 'dB/K', 'unit_dBmHz': 'dBm/Hz',
      'unit_h': 'h', 'unit_kHz': 'kHz', 'unit_ms2': 'm/s',
      'unit_bpsk': 'BPSK=1', 'unit_code': 'eg. 1/2', 'unit_01': '0~1', 'unit_c': '°C',
      'label_b_ele': 'Elevation', 'label_b_az': 'Azimuth',
      'label_sp_dist': 'Spherical Distance', 'label_dir_dist': 'Direct Distance',
      'label_delay': 'Propagation Delay', 'label_los': 'LOS Status',
      'label_el': 'Elevation', 'label_az': 'Azimuth',
      'label_range': 'Distance', 'label_polar': 'Polarization',
      'label_rt_delay': 'Round-Trip Delay', 'label_sat_state': 'Sat Status',
      'label_r1': '1st Fresnel Radius r', 'label_r2': 'Max Fresnel Radius',
      'label_max_los': 'Max LOS Distance', 'label_f_los': 'Fresnel LOS<br>Distance',
      'label_clear_d': 'Clearance Point d1', 'label_clear_h': 'Clearance Height r',
      'visible_yes': 'In View', 'visible_no': 'Out of View',
      'los_clear': 'Clear', 'los_block': 'Blocked',
      'radio_free': 'Free Space', 'radio_hata': 'Hata Model',
      'radio_big_city': 'Large City', 'radio_small_city': 'Small/Med City', 'radio_suburb': 'Suburb', 'radio_rural': 'Rural',
      'radio_low_lo': 'Low LO', 'radio_high_lo': 'High LO',
      'radio_wgs84': 'WGS84 Coord', 'radio_bj54': 'CGCS2000 Coord',
      'radio_prograde': 'Prograde Orbit', 'radio_retrograde': 'Retrograde Orbit',
      'gps_title': 'GPS Locate', 'gps_denied': 'Location permission denied. Enable in system settings.', 'gps_hint': 'Enable location permission', 'gps_label': 'Get Location', 'gps_insecure': 'GPS unavailable in browser. Use HTTPS or install the APP.', 'gps_unavailable': 'GPS signal unavailable. Check device location service.', 'gps_unsupported': 'This device does not support GPS.',
      'settings': 'Settings', 'settings_lang': 'Language', 'settings_theme': 'Theme',
      'settings_about': 'Author: Li Mingliang', 'settings_title': 'Settings', 'settings_close': 'Close',
      'settings_fontsize': 'Font Size',
      'lang_zh': '中文', 'lang_en': 'English',
      'theme_dark': 'Dark', 'theme_light': 'Light',
      'font_small': 'Small', 'font_medium': 'Medium', 'font_large': 'Large',
      'about_title': 'About aimSAT',
      'about_version': 'Version: V5.0',
      'about_author': 'Author: Li Mingliang',
      'about_email': 'Email: fourier1024@qq.com',
      'about_close': 'Close',
      'orbital_speed_note': 'Orbital Velocity: v = √(GM/r), GM = 3.986×10¹⁴ m³/s²',
      'orbital_period_note': 'Orbital Period: T = 2πr/v',
      'geo_condition_note': 'GEO Condition: Orbital Period = Earth Rotation Period (23h56m4s)'
    }
  };

  var currentLang = 'zh';
  var currentTheme = 'dark';

  function t(key) { return (I18N[currentLang] && I18N[currentLang][key]) || key; }

  function applyLanguage(lang) {
    currentLang = lang;
    // 更新所有带 data-i18n 属性的元素
    document.querySelectorAll('[data-i18n]').forEach(function(el) {
      var key = el.getAttribute('data-i18n');
      var text = t(key);
      if (text) el.textContent = text;
    });
    // 更新带 data-i18n-html 属性的元素（支持 <br> 等 HTML 标签）
    document.querySelectorAll('[data-i18n-html]').forEach(function(el) {
      var key = el.getAttribute('data-i18n-html');
      var text = t(key);
      if (text) el.innerHTML = text;
    });
    // 更新 data-i18n-title 属性（如 GPS 按钮的 title）
    document.querySelectorAll('[data-i18n-title]').forEach(function(el) {
      var key = el.getAttribute('data-i18n-title');
      var text = t(key);
      if (text) el.setAttribute('title', text);
    });
    // 更新 title
    document.title = t('app_title');
    // 更新 about 弹窗内容
    updateAboutText();
    // 更新 section subtitle (由 switchSection 设置，这里刷新当前 section)
    $('topSubtitle').textContent = t('drawer_sat');
    $('drawerHeader').textContent = t('drawer_header');
    // 更新设置面板语言芯片选中状态
    var langChips = document.querySelectorAll('#settingsLangOpts .settings-chip');
    langChips.forEach(function(c) { c.classList.toggle('selected', c.getAttribute('data-val') === lang); });
    // 持久化
    saveSettings();
  }

  function switchLang(lang) {
    applyLanguage(lang);
  }

  /* ===== Settings: Theme ===== */
  function switchTheme(theme) {
    applyTheme(theme);
  }
  function applyTheme(theme) {
    currentTheme = theme;
    document.documentElement.setAttribute('data-theme', theme);
    // 更新设置面板中的选中状态
    var themeItems = document.querySelectorAll('.settings-theme-item');
    themeItems.forEach(function(item) {
      item.classList.toggle('selected', item.getAttribute('data-val') === theme);
    });
    saveSettings();
  }

  /* ===== Settings: About Modal ===== */
  function showAbout() {
    var overlay = document.getElementById('aboutOverlay');
    if (overlay) overlay.classList.add('open');
  }

  function hideAbout() {
    var overlay = document.getElementById('aboutOverlay');
    if (overlay) overlay.classList.remove('open');
  }

  function updateAboutText() {
    var el;
    el = document.getElementById('aboutVersion'); if (el) el.textContent = t('about_version');
    el = document.getElementById('aboutAuthor'); if (el) el.textContent = t('about_author');
    el = document.getElementById('aboutEmail'); if (el) el.textContent = t('about_email');
    el = document.getElementById('aboutClose'); if (el) el.textContent = t('about_close');
  }

  /* ===== Settings: Persistence ===== */
  function saveSettings() {
    try {
      localStorage.setItem('aimsat_settings', JSON.stringify({
        lang: currentLang,
        theme: currentTheme
      }));
    } catch(e) {}
  }

  function loadSettings() {
    try {
      var raw = localStorage.getItem('aimsat_settings');
      if (raw) {
        var s = JSON.parse(raw);
        if (s.lang && I18N[s.lang]) currentLang = s.lang;
        if (s.theme && (s.theme === 'dark' || s.theme === 'light')) currentTheme = s.theme;
      }
    } catch(e) {}
  }

  function showSettingsPopup() {
    var overlay = document.getElementById('settingsOverlay');
    if (overlay) overlay.classList.add('open');
  }

  function hideSettingsPopup() {
    var overlay = document.getElementById('settingsOverlay');
    if (overlay) overlay.classList.remove('open');
  }

  /* ===== Init ===== */
  function init() {
    loadSettings();
    setEllipsoid(true);
    loadInputs();
    bindEvents();
    applyLanguage(currentLang);
    applyTheme(currentTheme);
    requestLocationPermission();
    checkGPS();
    var savedSection = localStorage.getItem('aimsat_section');
    switchSection(savedSection !== null ? parseInt(savedSection) : 5);
  }

  function checkGPS() {
    // 非安全上下文（file:// 或 http://）下浏览器会屏蔽定位，跳过检测
    if (!window.isSecureContext && typeof cordova === 'undefined') return;
    if (typeof navigator.geolocation !== 'undefined') {
      navigator.geolocation.getCurrentPosition(
        function() { hideGPSHint(); },
        function() { showGPSHint(); },
        { timeout: 3000, maximumAge: 300000 }
      );
    } else {
      showGPSHint();
    }
  }

  function showGPSHint() {
    document.querySelectorAll('.gps-hint').forEach(function(el) { el.classList.add('show'); });
  }
  function hideGPSHint() {
    document.querySelectorAll('.gps-hint').forEach(function(el) { el.classList.remove('show'); });
  }

  /* ===== Public API ===== */
  return {
    init: init,
    switchSection: switchSection,
    openDrawer: openDrawer,
    closeDrawer: closeDrawer,
    calcFresnel: calcFresnel,
    calcAntennaHeight: calcAntennaHeight,
    calcEarthMeasure: calcEarthMeasure,
    calcSatellite: calcSatellite,
    calcLinkBudget: calcLinkBudget,
    syncPowerFromDBw: syncPowerFromDBw,
    syncPowerFromW: syncPowerFromW,
    calcFreqSendToRecv: calcFreqSendToRecv,
    calcFreqRecvToSend: calcFreqRecvToSend,
    calcAntennaGain: calcAntennaGain,
    syncTempFromK: syncTempFromK,
    syncTempFromC: syncTempFromC,
    updateSNRChain: updateSNRChain,
    calcDegreeToDMS: calcDegreeToDMS,
    calcDMSToDegree: calcDMSToDegree,
    calcBLHtoXYZ: calcBLHtoXYZ,
    calcXYZtoBLH: calcXYZtoBLH,
    calcDoppler: calcDoppler,
    readGPS: readGPS,
    selectMode: selectMode,
    selectHataScene: selectHataScene,
    selectODULO: selectODULO,
    selectLNBLO: selectLNBLO,
    toggleODULO: toggleODULO,
    toggleLNBLO: toggleLNBLO,
    selectEllipsoid: selectEllipsoid,
    selectDopplerDir: selectDopplerDir,
    // Settings
    showSettingsPopup: showSettingsPopup,
    hideSettingsPopup: hideSettingsPopup,
    switchLang: switchLang,
    switchTheme: switchTheme,
    applyLanguage: applyLanguage,
    applyTheme: applyTheme,
    showAbout: showAbout,
    hideAbout: hideAbout,
    getCurrentLang: function() { return currentLang; },
    getCurrentTheme: function() { return currentTheme; },
    requestLocationPermission: requestLocationPermission
  };
})();

document.addEventListener('DOMContentLoaded', aimSAT.init);
document.addEventListener('deviceready', function() {
  aimSAT.requestLocationPermission();
}, false);
