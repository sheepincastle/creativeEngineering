<script>
  import { onMount, tick } from 'svelte';

  let ws = null;
  let isConnected = false;
  let wsReconnectTimer = null;

  // USB Web Serial 상태
  let usbPort = null;
  let usbReader = null;
  let usbWriter = null;
  let usbConnected = false;
  let usbHandshakeOk = false;
  let usbKeepAliveTimer = null;
  let usbHandshakeTimer = null;
  let usbDisconnecting = false;
  let usbWriteQueue = Promise.resolve();

  let isSimMode = false;
  let activeTab = 'monitor'; // 'monitor' | 'params' | 'terminal'

  // 활성 모터 채널 수 (펌웨어 NUM_MOTORS와 동기화: 1 또는 2)
  let numMotors = 2;

  // 시스템 진행 상태 (0:영점대기, 1:2번모터, 2:1번모터, 3:1번FSR, 4:2번FSR, 5:실행대기, 6:실행중)
  let systemState = 0;
  let nvsReady = false;

  const STAGES_DUAL = [
    { id: 0, label: '1. 영점 저장' },
    { id: 1, label: '2. 2번 모터' },
    { id: 2, label: '3. 1번 모터' },
    { id: 3, label: '4. 1번 FSR' },
    { id: 4, label: '5. 2번 FSR' },
    { id: 5, label: '6. 실행 대기' },
    { id: 6, label: '구동 중' }
  ];

  const STAGES_SINGLE = [
    { id: 0, label: '1. 영점 저장' },
    { id: 2, label: '2. 1번 모터' },
    { id: 3, label: '3. 1번 FSR' },
    { id: 5, label: '4. 실행 대기' },
    { id: 6, label: '구동 중' }
  ];

  // 튜닝 파라미터 (NVS 저장 대상)
  let emaAlpha = 0.25;
  let maxStepAlpha = 35.0;
  let expCurveK = 2.5;
  let couplingGamma = 0.25;
  let stallSafeDemand = 140;
  let stallCutoffDemand = 150;
  let stallProtectSec = 5.0;
  let pmax1 = 400;
  let pmax2 = 400;

  // 실시간 모니터링 상태
  let p1 = 0, fsrRaw1 = 0, flexAdc1 = 0, flexOk1 = false, fext1 = 0, fflx1 = 0, zero1 = 0, pcal1 = false, des1 = 0, desSrv1 = 0, a1 = 0, dem1 = 0, step1 = 0, target1 = 0, ext1 = 0, flx1 = 0, cal1 = false, stall1 = false, dir1 = 1;
  let p2 = 0, fsrRaw2 = 0, flexAdc2 = 0, flexOk2 = false, fext2 = 0, fflx2 = 0, zero2 = 0, pcal2 = false, des2 = 0, desSrv2 = 0, a2 = 0, dem2 = 0, step2 = 0, pure2 = 0, target2 = 0, ext2 = 0, flx2 = 0, cal2 = false, stall2 = false, dir2 = 1;
  let isPaused = false;
  let isCalibrating = false;
  let calibWait = true;
  let calibMsg = '상단 [🔌 USB 유선 연결] 버튼으로 아두이노 우노를 연결하세요.';

  // 가상 압력 시뮬레이터 상태 (실행 중일 때만 보드 연동)
  let simP1 = 0;
  let simP2 = 0;
  let simBlock1 = false;
  let simBlock2 = false;
  let lastSimSendAt = 0;
  let simTrailingTimer = null;

  // 시스템 터미널 로그 & 캔버스 참조
  let logs = [];
  let lastLogText = '시스템 초기화 완료. 보드 연결 대기 중...';
  let autoScroll = true;
  let terminalEl;
  let manualCmd = '';
  let expCurveCanvas;

  function addLog(level, msg) {
    const now = new Date();
    const time = now.toTimeString().split(' ')[0] + '.' + String(now.getMilliseconds()).padStart(3, '0');
    const lvl = (level || 'info').toLowerCase();
    logs = [...logs.slice(-300), { time, level: lvl, msg }];
    lastLogText = `[${time}] ${msg}`;
    if (autoScroll && terminalEl) {
      tick().then(() => {
        if (terminalEl) terminalEl.scrollTop = terminalEl.scrollHeight;
      });
    }
  }

  function clearLogs() {
    logs = [];
    addLog('info', '터미널 로그가 초기화되었습니다.');
  }

  function computeExpAlpha(demand, maxStep, k) {
    if (demand === 0) return 0;
    const sign = demand > 0 ? 1 : -1;
    const absD = Math.min(Math.abs(demand), 180.0);
    const norm = absD / 180.0;
    const safeK = Math.max(k, 0.05);
    const factor = (Math.exp(safeK * norm) - 1.0) / (Math.exp(safeK) - 1.0);
    const step = Math.max(1, Math.round(maxStep * factor));
    return sign * step;
  }

  $: safeAlphaPreview = computeExpAlpha(stallSafeDemand, maxStepAlpha, expCurveK);
  $: isSingleMotor = numMotors === 1;
  $: stageList = isSingleMotor ? STAGES_SINGLE : STAGES_DUAL;
  $: boardConnected = isConnected || (usbConnected && usbHandshakeOk);
  $: steps1 = flx1 > 0 ? (flx1 + 1) : 0;
  $: steps2 = flx2 > 0 ? (flx2 + 1) : 0;
  $: fext1Volt = ((fext1 / 1023) * 5.0).toFixed(2);
  $: fext2Volt = ((fext2 / 1023) * 5.0).toFixed(2);
  $: hasStall = isSingleMotor ? stall1 : (stall1 || stall2);
  $: pct1 = Math.min(100, Math.round((p1 / Math.max(100, pmax1)) * 100));
  $: pct2 = Math.min(100, Math.round((p2 / Math.max(100, pmax2)) * 100));
  $: if (simP1 > pmax1) simP1 = pmax1;
  $: if (simP2 > pmax2) simP2 = pmax2;
  $: isRunning = systemState === 6;

  function drawExpCurve(canvas, maxStep, k, safeDemand) {
    if (!canvas) return;
    const ctx = canvas.getContext('2d');
    if (!ctx) return;

    const w = canvas.width;
    const h = canvas.height;
    ctx.clearRect(0, 0, w, h);

    const padL = 40, padR = 18, padT = 16, padB = 26;
    const pw = w - padL - padR;
    const ph = h - padT - padB;

    ctx.strokeStyle = '#1e293b';
    ctx.lineWidth = 1;
    for (let i = 0; i <= 4; i++) {
      const y = padT + (ph * i) / 4;
      ctx.beginPath();
      ctx.moveTo(padL, y);
      ctx.lineTo(padL + pw, y);
      ctx.stroke();
    }
    for (let deg = 0; deg <= 180; deg += 30) {
      const x = padL + (deg / 180) * pw;
      ctx.beginPath();
      ctx.moveTo(x, padT);
      ctx.lineTo(x, padT + ph);
      ctx.stroke();
      ctx.fillStyle = '#64748b';
      ctx.font = '10px sans-serif';
      ctx.fillText(deg + '°', x - 8, h - 8);
    }

    const maxY = Math.max(40, maxStep);
    ctx.fillStyle = '#64748b';
    ctx.font = '10px sans-serif';
    ctx.fillText(Math.round(maxY) + '°', 6, padT + 8);
    ctx.fillText('0°', 16, padT + ph);

    const safeX = padL + (safeDemand / 180.0) * pw;
    ctx.strokeStyle = 'rgba(245, 158, 11, 0.5)';
    ctx.setLineDash([4, 4]);
    ctx.beginPath();
    ctx.moveTo(safeX, padT);
    ctx.lineTo(safeX, padT + ph);
    ctx.stroke();
    ctx.setLineDash([]);

    ctx.strokeStyle = '#38bdf8';
    ctx.lineWidth = 2.5;
    ctx.beginPath();
    for (let d = 0; d <= 180; d++) {
      const a = computeExpAlpha(d, maxStep, k);
      const x = padL + (d / 180.0) * pw;
      const y = padT + ph - (a / maxY) * ph;
      if (d === 0) ctx.moveTo(x, y);
      else ctx.lineTo(x, y);
    }
    ctx.stroke();

    const safeAlpha = computeExpAlpha(safeDemand, maxStep, k);
    const safeY = padT + ph - (safeAlpha / maxY) * ph;
    ctx.fillStyle = '#10b981';
    ctx.beginPath();
    ctx.arc(safeX, safeY, 4.5, 0, Math.PI * 2);
    ctx.fill();
  }

  $: if (activeTab === 'params' && expCurveCanvas) {
    drawExpCurve(expCurveCanvas, maxStepAlpha, expCurveK, stallSafeDemand);
  }

  function isWsOpen() {
    return !!(ws && ws.readyState === WebSocket.OPEN);
  }

  function isAnyTransportOpen() {
    return isWsOpen() || usbConnected;
  }

  function sendSimPacket(enable) {
    lastSimSendAt = Date.now();
    const packet = JSON.stringify({
      cmd: 'set_sim',
      enable,
      p1: enable ? (Number(simP1) || 0) : 0,
      p2: enable ? (Number(simP2) || 0) : 0,
      b1: enable ? !!simBlock1 : false,
      b2: enable ? !!simBlock2 : false
    });
    if (isWsOpen()) {
      ws.send(packet);
    } else if (usbConnected) {
      sendUsbPacket(packet);
    }
  }

  function scheduleSimSync() {
    if (!isAnyTransportOpen()) return;
    const now = Date.now();
    const elapsed = now - lastSimSendAt;
    if (elapsed >= 40 && !simTrailingTimer) {
      sendSimPacket(true);
      return;
    }
    if (!simTrailingTimer) {
      simTrailingTimer = setTimeout(() => {
        simTrailingTimer = null;
        if (isSimMode && isAnyTransportOpen()) {
          sendSimPacket(true);
        }
      }, Math.max(10, 40 - elapsed));
    }
  }

  function toggleSimMode(enabled) {
    if (!isAnyTransportOpen()) {
      isSimMode = false;
      addLog('warn', '먼저 아두이노 우노에 USB로 연결하세요.');
      return;
    }
    if (enabled && !isRunning) {
      isSimMode = false;
      addLog('warn', '모든 캘리브레이션을 완료하고 실행 모드(6단계)에 진입한 뒤 가상 압력을 사용할 수 있습니다.');
      return;
    }
    isSimMode = enabled;
    if (simTrailingTimer) {
      clearTimeout(simTrailingTimer);
      simTrailingTimer = null;
    }
    if (enabled) {
      addLog('warn', '웹 가상 압력 연동(HIL) 모드 활성화 -> 슬라이더 조작 시 1:1:1 LUT로 서보 구동');
      sendSimPacket(true);
    } else {
      addLog('info', '웹 가상 압력 모드 해제 -> 실물 FSR 입력 복귀');
      sendSimPacket(false);
    }
  }

  function onSimInput() {
    if (!isSimMode) {
      toggleSimMode(true);
      return;
    }
    if (isAnyTransportOpen()) {
      scheduleSimSync();
    }
  }

  function handleIncomingPayload(data) {
    if (!data || typeof data !== 'object') return;
    if (usbConnected && !usbHandshakeOk) {
      usbHandshakeOk = true;
      if (usbHandshakeTimer) {
        clearInterval(usbHandshakeTimer);
        usbHandshakeTimer = null;
      }
      addLog('info', '아두이노 우노 USB 통신 핸드셰이크 완료! 실시간 데이터 수신 중입니다.');
      sendUsbPacket(JSON.stringify({ cmd: 'get_config' }));
    }

    if (data.type === 'log') {
      addLog(data.level, data.msg);
      return;
    }
    if (data.type === 'config') {
      if (data.motors !== undefined)     numMotors = data.motors;
      if (data.state !== undefined)      systemState = data.state;
      if (data.nvs_ready !== undefined)  nvsReady = !!data.nvs_ready;
      if (data.sim !== undefined)        isSimMode = !!data.sim;
      if (data.ema_alpha !== undefined)  emaAlpha = Number(data.ema_alpha.toFixed(2));
      if (data.max_step !== undefined)   maxStepAlpha = Number(data.max_step.toFixed(1));
      if (data.exp_k !== undefined)      expCurveK = Number(data.exp_k.toFixed(2));
      if (data.gamma !== undefined)      couplingGamma = Number(data.gamma.toFixed(2));
      if (data.stall_safe !== undefined) stallSafeDemand = data.stall_safe;
      if (data.stall_cut !== undefined)  stallCutoffDemand = data.stall_cut;
      if (data.stall_ms !== undefined)   stallProtectSec = Number((data.stall_ms / 1000).toFixed(1));
      if (data.ext1 !== undefined) ext1 = data.ext1;
      if (data.flx1 !== undefined) flx1 = data.flx1;
      if (data.cal1 !== undefined) cal1 = !!data.cal1;
      if (data.pcal1 !== undefined) pcal1 = !!data.pcal1;
      if (data.pmax1 !== undefined) pmax1 = data.pmax1;
      if (data.zero1 !== undefined) zero1 = data.zero1;
      if (data.fext1 !== undefined) fext1 = data.fext1;
      if (data.fflx1 !== undefined) fflx1 = data.fflx1;
      if (data.ext2 !== undefined) ext2 = data.ext2;
      if (data.flx2 !== undefined) flx2 = data.flx2;
      if (data.cal2 !== undefined) cal2 = !!data.cal2;
      if (data.pcal2 !== undefined) pcal2 = !!data.pcal2;
      if (data.pmax2 !== undefined) pmax2 = data.pmax2;
      if (data.zero2 !== undefined) zero2 = data.zero2;
      if (data.fext2 !== undefined) fext2 = data.fext2;
      if (data.fflx2 !== undefined) fflx2 = data.fflx2;
      return;
    }

    // 실시간 텔레메트리
    if (data.motors !== undefined) numMotors = data.motors;
    if (data.state !== undefined) systemState = data.state;
    if (data.nvs_ready !== undefined) nvsReady = !!data.nvs_ready;
    if (data.sim !== undefined && Date.now() - lastSimSendAt > 400) {
      isSimMode = !!data.sim;
    }

    p1 = data.p ?? 0;
    if (data.fsr_raw !== undefined) fsrRaw1 = data.fsr_raw;
    if (data.flex_adc !== undefined) flexAdc1 = data.flex_adc;
    if (data.flex_ok !== undefined) flexOk1 = !!data.flex_ok;
    if (data.fext !== undefined) fext1 = data.fext;
    if (data.fflx !== undefined) fflx1 = data.fflx;
    if (data.pmax1 !== undefined) pmax1 = data.pmax1;
    if (data.pcal1 !== undefined) pcal1 = !!data.pcal1;
    if (data.zero1 !== undefined) zero1 = data.zero1;
    des1 = data.des ?? 0;
    desSrv1 = data.d_srv ?? 0;
    a1 = data.a ?? 0;
    dem1 = data.dem ?? 0;
    step1 = data.step ?? 0;
    target1 = data.target ?? 0;
    if (data.ext !== undefined) ext1 = data.ext;
    if (data.flx !== undefined) flx1 = data.flx;
    if (data.cal !== undefined) cal1 = !!data.cal;
    if (data.dir1 !== undefined) dir1 = data.dir1;
    stall1 = !!data.stall;

    p2 = data.p2 ?? 0;
    if (data.fsr_raw2 !== undefined) fsrRaw2 = data.fsr_raw2;
    if (data.flex_adc2 !== undefined) flexAdc2 = data.flex_adc2;
    if (data.flex_ok2 !== undefined) flexOk2 = !!data.flex_ok2;
    if (data.fext2 !== undefined) fext2 = data.fext2;
    if (data.fflx2 !== undefined) fflx2 = data.fflx2;
    if (data.pmax2 !== undefined) pmax2 = data.pmax2;
    if (data.pcal2 !== undefined) pcal2 = !!data.pcal2;
    if (data.zero2 !== undefined) zero2 = data.zero2;
    des2 = data.des2 ?? 0;
    desSrv2 = data.d_srv2 ?? 0;
    a2 = data.a2 ?? 0;
    dem2 = data.dem2 ?? 0;
    step2 = data.step2 ?? 0;
    pure2 = data.pure2 ?? 0;
    target2 = data.target2 ?? 0;
    if (data.ext2 !== undefined) ext2 = data.ext2;
    if (data.flx2 !== undefined) flx2 = data.flx2;
    if (data.cal2 !== undefined) cal2 = !!data.cal2;
    if (data.dir2 !== undefined) dir2 = data.dir2;
    stall2 = !!data.stall2;

    isPaused = !!data.paused;
    isCalibrating = !!data.calibrating;
    calibWait = !!data.calib_wait;
    calibMsg = data.calib_msg ?? '';
  }

  const usbEncoder = new TextEncoder();

  // 직렬화된 USB 송신 큐 (ping과 버튼 명령 충돌 방지)
  function sendUsbPacket(str) {
    if (!usbWriter || !usbConnected) return Promise.resolve();
    const bytes = usbEncoder.encode(str + '\n');
    usbWriteQueue = usbWriteQueue
      .then(async () => {
        if (!usbWriter || !usbConnected) return;
        await usbWriter.write(bytes);
      })
      .catch((e) => {
        addLog('err', 'USB 시리얼 전송 오류: ' + e.message);
        disconnectUsbSerial(true);
      });
    return usbWriteQueue;
  }

  async function resetEsp32ViaUsb() {
    if (!usbPort || !usbConnected) return;
    try {
      addLog('warn', '아두이노 우노 하드웨어 리셋(DTR 펄스)을 전송합니다...');
      usbHandshakeOk = false;
      await usbPort.setSignals({ dataTerminalReady: true, requestToSend: true });
      await new Promise((r) => setTimeout(r, 120));
      await usbPort.setSignals({ dataTerminalReady: false, requestToSend: false });
      startUsbHandshakePoller();
    } catch (e) {
      addLog('err', '아두이노 우노 리셋 실패: ' + e.message);
    }
  }

  function startUsbHandshakePoller() {
    if (usbHandshakeTimer) clearInterval(usbHandshakeTimer);
    let tries = 0;
    usbHandshakeTimer = setInterval(() => {
      if (!usbConnected || usbHandshakeOk) {
        clearInterval(usbHandshakeTimer);
        usbHandshakeTimer = null;
        return;
      }
      tries++;
      sendUsbPacket(JSON.stringify({ cmd: 'get_config' }));
      if (tries === 4) {
        addLog('warn', '아두이노 우노 응답 대기 중... 보드가 멈춰 있다면 상단 [🔄 보드 리셋] 또는 우노의 RESET 버튼을 눌러보세요.');
      }
    }, 1500);
  }

  async function readUsbLoop(port) {
    const decoder = new TextDecoder();
    let buffer = '';
    try {
      while (port.readable && usbConnected && usbPort === port) {
        usbReader = port.readable.getReader();
        try {
          while (true) {
            const { value, done } = await usbReader.read();
            if (done) break;
            if (value) {
              buffer += decoder.decode(value, { stream: true });
              let nlIdx;
              while ((nlIdx = buffer.indexOf('\n')) >= 0) {
                const line = buffer.slice(0, nlIdx).replace(/\r$/, '');
                buffer = buffer.slice(nlIdx + 1);
                if (!line) continue;
                if (line.startsWith('@JSON:')) {
                  try {
                    handleIncomingPayload(JSON.parse(line.slice(6)));
                  } catch (e) {}
                } else {
                  // 일반 시리얼 출력도 터미널에 표시하여 보드 동작 상태 확인 가능
                  addLog('serial', line);
                }
              }
            }
          }
        } finally {
          try { usbReader.releaseLock(); } catch (e) {}
          usbReader = null;
        }
      }
    } catch (e) {
      if (!usbDisconnecting && usbConnected) {
        addLog('err', 'USB 시리얼 수신 연결이 끊어졌습니다: ' + e.message);
      }
    }
    if (!usbDisconnecting && usbConnected && usbPort === port) {
      await disconnectUsbSerial(true);
    }
  }

  async function openUsbPort(port) {
    if (!port) return;
    if (usbConnected) {
      await disconnectUsbSerial(true);
    }
    await port.open({ baudRate: 115200 });
    try {
      await port.setSignals({ dataTerminalReady: false, requestToSend: false });
    } catch (e) {}

    if (wsReconnectTimer) {
      clearTimeout(wsReconnectTimer);
      wsReconnectTimer = null;
    }
    if (ws) {
      try { ws.close(); } catch (e) {}
    }

    usbPort = port;
    usbConnected = true;
    usbHandshakeOk = false;
    isSimMode = false;
    usbWriteQueue = Promise.resolve();
    usbWriter = port.writable ? port.writable.getWriter() : null;
    addLog('info', 'USB 시리얼 포트(115200bps) 열림 -> 아두이노 우노와 핸드셰이크 시도 중...');

    readUsbLoop(port);
    startUsbHandshakePoller();

    if (usbKeepAliveTimer) clearInterval(usbKeepAliveTimer);
    usbKeepAliveTimer = setInterval(() => {
      if (usbConnected && usbHandshakeOk) sendUsbPacket(JSON.stringify({ cmd: 'ping' }));
    }, 2000);
  }

  async function connectUsbSerial() {
    if (!('serial' in navigator)) {
      const msg = '현재 브라우저/주소에서는 Web Serial API를 사용할 수 없습니다. 프로젝트 폴더의 open_dashboard.bat를 실행해 Chrome 또는 Edge(http://localhost:8080)에서 열어주세요.';
      addLog('err', msg);
      alert(msg);
      return;
    }
    try {
      const port = await navigator.serial.requestPort();
      await openUsbPort(port);
    } catch (e) {
      if (e && e.name === 'NotFoundError') return;
      addLog('err', 'USB 포트 열기 실패 (PlatformIO 시리얼 모니터가 열려 있다면 먼저 닫으세요!): ' + e.message);
    }
  }

  async function disconnectUsbSerial(silent = false) {
    if (usbDisconnecting) return;
    usbDisconnecting = true;
    try {
      if (usbKeepAliveTimer) {
        clearInterval(usbKeepAliveTimer);
        usbKeepAliveTimer = null;
      }
      if (usbHandshakeTimer) {
        clearInterval(usbHandshakeTimer);
        usbHandshakeTimer = null;
      }
      if (simTrailingTimer) {
        clearTimeout(simTrailingTimer);
        simTrailingTimer = null;
      }
      if (usbConnected && usbWriter) {
        try {
          await usbWriter.write(usbEncoder.encode('{"cmd":"disconnect_usb"}\n'));
        } catch (e) {}
      }
      usbConnected = false;
      usbHandshakeOk = false;
      isSimMode = false;
      if (usbReader) {
        try { await usbReader.cancel(); } catch (e) {}
        try { usbReader.releaseLock(); } catch (e) {}
        usbReader = null;
      }
      if (usbWriter) {
        try { usbWriter.releaseLock(); } catch (e) {}
        usbWriter = null;
      }
      if (usbPort) {
        try { await usbPort.close(); } catch (e) {}
        usbPort = null;
      }
      if (!silent) {
        addLog('warn', 'USB 유선 시리얼 연결을 해제했습니다.');
      }
    } finally {
      usbDisconnecting = false;
    }
  }

  function toggleUsbSerial() {
    if (usbConnected) {
      disconnectUsbSerial(false);
    } else {
      connectUsbSerial();
    }
  }

  function isLocalDashboardOrigin() {
    const h = window.location.hostname;
    return (window.location.protocol === 'file:' || !h || h === 'localhost' || h === '127.0.0.1');
  }

  function connectWs() {
    if (usbConnected) return;
    // [UNO 전환: Wi-Fi WebSocket 비활성화 — USB Web Serial 전용 모드]
    addLog('info', '아두이노 우노(USB 전용) 로컬 대시보드 모드입니다. 상단 [🔌 USB 유선 연결] 버튼을 눌러 보드를 연결하세요 (PlatformIO 모니터는 먼저 닫아야 합니다).');
    return;

    // if (isLocalDashboardOrigin()) {
    //   addLog('info', '로컬 대시보드 모드입니다. 상단 [🔌 USB 유선 연결] 버튼을 눌러 ESP32를 연결하세요 (PlatformIO 모니터는 먼저 닫아야 합니다).');
    //   return;
    // }
    //
    // const host = window.location.hostname || '192.168.4.1';
    // ws = new WebSocket(`ws://${host}/ws`);
    //
    // ws.onopen = () => {
    //   isConnected = true;
    //   isSimMode = false;
    //   addLog('info', `ESP32 Wi-Fi 웹소켓(ws://${host}/ws)에 연결되었습니다.`);
    //   sendCmd('get_config');
    // };
    //
    // ws.onclose = () => {
    //   if (simTrailingTimer) {
    //     clearTimeout(simTrailingTimer);
    //     simTrailingTimer = null;
    //   }
    //   const wasConnected = isConnected;
    //   isConnected = false;
    //   if (wasConnected) isSimMode = false;
    //   if (usbConnected) return;
    //   if (wasConnected) {
    //     addLog('err', '웹소켓 연결이 끊어졌습니다. 1.5초 후 재연결합니다...');
    //   }
    //   wsReconnectTimer = setTimeout(connectWs, 1500);
    // };
    //
    // ws.onmessage = (evt) => {
    //   try {
    //     handleIncomingPayload(JSON.parse(evt.data));
    //   } catch (e) {}
    // };
  }

  function sendCmd(cmd, payload = {}) {
    const packet = JSON.stringify({ cmd, ...payload });
    if (isWsOpen()) {
      ws.send(packet);
    } else if (usbConnected) {
      sendUsbPacket(packet);
    } else {
      addLog('warn', `[미연결] 명령(${cmd})을 보낼 수 없습니다. 먼저 상단 [🔌 USB 유선 연결]로 아두이노 우노에 연결하세요.`);
    }
  }

  function handleStallChange() {
    if (stallCutoffDemand < stallSafeDemand) {
      stallCutoffDemand = stallSafeDemand;
    }
    sendCmd('set_stall_params', {
      safe: Number(stallSafeDemand),
      cutoff: Number(stallCutoffDemand),
      ms: Math.round(Number(stallProtectSec) * 1000)
    });
  }

  function sendManualCommand() {
    const raw = manualCmd.trim();
    if (!raw) return;
    manualCmd = '';
    if (raw.startsWith('{')) {
      try {
        const parsed = JSON.parse(raw);
        sendCmd(parsed.cmd, parsed);
      } catch (e) {
        addLog('err', 'JSON 파싱 오류: ' + e.message);
      }
    } else {
      sendCmd(raw);
    }
  }

  onMount(() => {
    addLog('info', '여섯 번째 손가락 통합 대시보드가 시작되었습니다.');
    connectWs();
    if ((window.location.hostname === 'localhost' || window.location.hostname === '127.0.0.1') && 'serial' in navigator) {
      navigator.serial.getPorts().then((ports) => {
        if (ports.length === 1 && !usbConnected) {
          openUsbPort(ports[0]).catch((err) => {
            addLog('warn', '기존 USB 포트 자동 연결 실패 (시리얼 모니터 등이 열려 있다면 닫고 [🔌 USB 유선 연결]을 눌러주세요): ' + err.message);
          });
        }
      }).catch(() => {});
    }
    if ('serial' in navigator) {
      navigator.serial.addEventListener('disconnect', (evt) => {
        if (usbPort && evt.target === usbPort) {
          disconnectUsbSerial(false);
        }
      });
    }
  });
</script>

<main class="container">
  <!-- 상단 헤더 -->
  <header>
    <div>
      <h1>🦾 여섯 번째 손가락 통합 제어 시스템</h1>
      <p class="subtitle">양방향(0→180→0) 와이어 유격 보상 1:1:1 LUT & 기하평균 FSR 제어</p>
    </div>
    <div class="header-right">
      <div class="status-badge">
        <div class="status-dot" class:online={boardConnected} class:sim={usbConnected && !usbHandshakeOk}></div>
        <span>
          {#if usbConnected && usbHandshakeOk}
            Uno USB 연결됨
          {:else if usbConnected}
            USB 응답 대기중...
          {:else if isConnected}
            Wi-Fi 연결됨
          {:else}
            보드 미연결
          {/if}
        </span>
      </div>
      <button class="btn" class:btn-primary={!usbConnected} class:btn-danger={usbConnected} on:click={toggleUsbSerial}>
        {usbConnected ? '🔌 USB 해제' : '🔌 USB 유선 연결'}
      </button>
      {#if usbConnected}
        <button class="btn" on:click={resetEsp32ViaUsb} title="아두이노 우노 재시작 (DTR 리셋)">
          🔄 보드 리셋
        </button>
      {/if}
      {#if isRunning}
        <button class="btn" class:btn-accent={isPaused} class:btn-warn={!isPaused} on:click={() => sendCmd('toggle_pause')}>
          {isPaused ? '🔓 잠금 해제' : '⏸️ 일시정지'}
        </button>
      {/if}
    </div>
  </header>

  <!-- 6단계 진행 상태 바 -->
  <section class="stepper">
    {#each stageList as st}
      <div class="step-item" class:done={systemState > st.id} class:active={systemState === st.id}>
        <div class="step-dot">{systemState > st.id ? '✓' : ''}</div>
        <span>{st.label}</span>
      </div>
    {/each}
  </section>

  <!-- 현재 단계 BOOT 대기 / 보정 진행 배너 -->
  {#if !isRunning || isCalibrating}
    <div class="calib-banner" class:waiting={!isCalibrating}>
      <div class="calib-banner-row">
        <div>
          <div class="calib-banner-title">
            {isCalibrating
              ? `🔄 [진행중] ${calibMsg}`
              : `🔘 [대기중] ${calibMsg}`}
          </div>
          <div class="calib-banner-sub">
            {isCalibrating
              ? '중단하려면 확장 보드의 버튼(D2) 또는 우측 [중단] 버튼을 누르세요.'
              : (nvsReady && systemState !== 5
                  ? '아두이노 우노 확장 보드의 버튼(D2) 또는 우측 [다음 단계 진행] 버튼을 누르면 1초 뒤 시작됩니다. (D2 1.5초 길게 누름: 저장된 EEPROM LUT로 바로 이동)'
                  : '아두이노 우노 확장 보드의 버튼(D2) 또는 우측 [다음 단계 진행] 버튼을 누르면 1초 뒤 시작됩니다.')}
          </div>
        </div>
        <div class="banner-actions">
          {#if isCalibrating}
            <button class="btn btn-danger" on:click={() => sendCmd('cancel_calib')}>
              ❌ 중단
            </button>
          {:else}
            <button class="btn btn-accent" disabled={!boardConnected} on:click={() => sendCmd('confirm_boot')}>
              🔘 다음 단계 진행 (D2)
            </button>
            {#if nvsReady && systemState !== 5}
              <button class="btn btn-primary" disabled={!boardConnected} on:click={() => sendCmd('use_saved_nvs')}>
                ⚡ 저장된 EEPROM LUT로 실행 대기
              </button>
            {/if}
          {/if}
        </div>
      </div>
    </div>
  {/if}

  <!-- 상단 핵심 상태 요약 바 -->
  <section class="quick-grid">
    <div class="pill">
      <span>연결 상태</span>
      {#if boardConnected}
        <strong class="ok">{usbConnected ? '🔌 USB 직결' : '📶 Wi-Fi AP'}</strong>
      {:else}
        <strong class="danger">미연결</strong>
      {/if}
    </div>
    <div class="pill">
      <span>동작 상태</span>
      {#if isRunning}
        <strong class:danger={isPaused} class:ok={!isPaused}>{isPaused ? '🔒 잠금됨' : '🟢 1:1:1 LUT 구동중'}</strong>
      {:else if isCalibrating}
        <strong class="primary">🔄 캘리브레이션 중</strong>
      {:else}
        <strong class="warn">⏳ 단계 대기 (서보 0°)</strong>
      {/if}
    </div>
    <div class="pill">
      <span>1:1:1 LUT 상태</span>
      {#if nvsReady}
        <strong class="ok">✅ 보정 완료 (EEPROM)</strong>
      {:else if cal1 || cal2}
        <strong class="warn">⚠️ 일부 완료</strong>
      {:else}
        <strong class="danger">❌ 미보정 (필수)</strong>
      {/if}
    </div>
    <div class="pill">
      <span>과부하 보호</span>
      <strong class:danger={hasStall} class:ok={!hasStall}>
        {hasStall ? `⚠️ 제한 (${stallSafeDemand}°)` : '정상'}
      </strong>
    </div>
  </section>

  <!-- 탭 네비게이션 -->
  <nav class="tab-nav">
    <button class="tab-btn" class:active={activeTab === 'monitor'} on:click={() => activeTab = 'monitor'}>
      📊 실시간 모니터링
    </button>
    <button class="tab-btn" class:active={activeTab === 'params'} on:click={() => activeTab = 'params'}>
      ⚙️ 파라미터 & 캘리브레이션
    </button>
    <button class="tab-btn" class:active={activeTab === 'terminal'} on:click={() => activeTab = 'terminal'}>
      💻 시스템 터미널 <span class="tab-badge">{logs.length}</span>
    </button>
  </nav>

  <!-- [탭 1] 실시간 모니터링 -->
  {#if activeTab === 'monitor'}
    <div class="motor-grid">
      <!-- 1번 모터 -->
      <section class="card">
        <div class="card-head">
          <h2>1번 모터 (바깥쪽 1·2번 마디)</h2>
          <span class="tag">{(cal1 && pcal1) ? `✅ 1:1:1 LUT (${steps1}단계)` : (cal1 ? '🦾 모터만 완료' : '❌ 미보정')}</span>
        </div>
        <div class="metric-grid">
          <div class="metric-box">
            <div class="label">목표 손가락 각도</div>
            <div class="val">{des1}°</div>
            <div class="sub">FSR 1 (기하평균): {p1} / {pmax1} ({pct1}%)</div>
            <div class="sub adc-sub">RAW: {fsrRaw1} (영점 {zero1}) · LUT 서보 {desSrv1}°</div>
          </div>
          <div class="metric-box">
            <div class="label">플렉스 현재 각도</div>
            <div class="val green">{a1}°</div>
            <div class="sub">유격 LUT: {dir1 >= 0 ? '▲ 상승(0→max)' : '▼ 하강(max→0)'}</div>
            <div class="sub adc-sub" class:adc-err={boardConnected && !flexOk1}>
              Flex ADC: {flexAdc1} (0°={fext1} · {fext1Volt}V){(boardConnected && !flexOk1) ? ' (범위밖)' : ''}
            </div>
          </div>
          <div class="metric-box highlight-span">
            <div>
              <div class="label">서보 변화량 (α₁)</div>
              <div class="val warn">{step1 > 0 ? `+${step1}` : step1}°</div>
              <div class="sub">서보 오차: {dem1 > 0 ? `+${dem1}` : dem1}°</div>
            </div>
            <div class="v-sep"></div>
            <div>
              <div class="label">서보 지령 각도</div>
              <div class="val">{target1}°</div>
              <div class="sub">한계: 0° ~ {flx1}°</div>
            </div>
          </div>
        </div>
        <div class="range-info">
          <span>가동범위: <strong class="ok">0° ~ {flx1}°</strong> ({steps1}단계)</span>
          <span class:danger={stall1}>{stall1 ? `⚠️ 과부하 제한 (${stallSafeDemand}°)` : '정상'}</span>
        </div>
        <div class="bar-bg">
          <div class="range-window" style="left: 0%; width: {(flx1 / 180) * 100}%"></div>
          <div class="bar-fill green" style="width: {((isCalibrating ? target1 : a1) / 180) * 100}%"></div>
          <div class="marker-dot" style="left: {(des1 / 180) * 100}%" title="목표 각도"></div>
        </div>
      </section>

      <!-- 2번 모터 -->
      <section class="card" class:dimmed={isSingleMotor}>
        <div class="card-head">
          <h2>2번 모터 (손날 쪽 3번 마디)</h2>
          <span class="tag">{(cal2 && pcal2) ? `✅ 1:1:1 LUT (${steps2}단계)` : (cal2 ? '🦾 모터만 완료' : '❌ 미보정')}</span>
        </div>
        {#if isSingleMotor}
          <div class="single-notice">
            ℹ️ 단일 모터 모드(NUM_MOTORS = 1)이므로 2번 모터 채널은 비활성화되어 있습니다.
          </div>
        {/if}
        <div class="metric-grid">
          <div class="metric-box">
            <div class="label">목표 손가락 각도</div>
            <div class="val">{des2}°</div>
            <div class="sub">FSR 2 (기하평균): {p2} / {pmax2} ({pct2}%)</div>
            <div class="sub adc-sub">RAW: {fsrRaw2} (영점 {zero2}) · LUT 서보 {desSrv2}°</div>
          </div>
          <div class="metric-box">
            <div class="label">플렉스 현재 각도</div>
            <div class="val green">{a2}°</div>
            <div class="sub">유격 LUT: {dir2 >= 0 ? '▲ 상승(0→max)' : '▼ 하강(max→0)'}</div>
            <div class="sub adc-sub" class:adc-err={boardConnected && !flexOk2}>
              Flex ADC: {flexAdc2} (0°={fext2} · {fext2Volt}V){(boardConnected && !flexOk2) ? ' (범위밖)' : ''}
            </div>
          </div>
          <div class="metric-box highlight-span">
            <div>
              <div class="label">서보 변화량 (α₂)</div>
              <div class="val purple">{step2 > 0 ? `+${step2}` : step2}°</div>
              <div class="sub">순수 {pure2 > 0 ? `+${pure2}` : pure2}° - γ·α₁</div>
            </div>
            <div class="v-sep"></div>
            <div>
              <div class="label">서보 지령 각도</div>
              <div class="val">{target2}°</div>
              <div class="sub">한계: 0° ~ {flx2}°</div>
            </div>
          </div>
        </div>
        <div class="range-info">
          <span>가동범위: <strong class="ok">0° ~ {flx2}°</strong> ({steps2}단계)</span>
          <span class:danger={stall2}>{stall2 ? `⚠️ 과부하 제한 (${stallSafeDemand}°)` : '정상'}</span>
        </div>
        <div class="bar-bg">
          <div class="range-window" style="left: 0%; width: {(flx2 / 180) * 100}%"></div>
          <div class="bar-fill green" style="width: {((isCalibrating ? target2 : a2) / 180) * 100}%"></div>
          <div class="marker-dot" style="left: {(des2 / 180) * 100}%" title="목표 각도"></div>
        </div>
      </section>
    </div>

    <!-- 가상 압력 테스트 패널 (실행 모드 진입 후 활성화 가능) -->
    <div class="sim-panel" class:dimmed={!isRunning}>
      <div class="sim-head">
        <span class="sim-title">🎮 가상 FSR 압력 테스트 (캘리브레이션 완료 후 실행 모드에서 서보 직접 테스트)</span>
        <label class="sim-chk">
          <input type="checkbox" checked={isSimMode} disabled={!isRunning || !boardConnected} on:change={(e) => toggleSimMode(e.target.checked)} />
          가상 압력 조작 활성화
        </label>
      </div>
      <div class="motor-grid" style="gap:10px;">
        <div>
          <div class="range-info">
            <span>1번 가상 FSR: <strong>{simP1}</strong> / {pmax1}</span>
            <label>물체 접촉: <input type="checkbox" bind:checked={simBlock1} disabled={!isRunning} on:change={onSimInput} /></label>
          </div>
          <input type="range" min="0" max={pmax1} step="2" bind:value={simP1} disabled={!isRunning} on:input={onSimInput} />
        </div>
        <div class:dimmed={isSingleMotor}>
          <div class="range-info">
            <span>2번 가상 FSR: <strong>{simP2}</strong> / {pmax2}</span>
            <label>물체 접촉: <input type="checkbox" bind:checked={simBlock2} disabled={!isRunning || isSingleMotor} on:change={onSimInput} /></label>
          </div>
          <input type="range" min="0" max={pmax2} step="2" bind:value={simP2} disabled={!isRunning || isSingleMotor} on:input={onSimInput} />
        </div>
      </div>
    </div>
  {/if}

  <!-- [탭 2] 파라미터 & 캘리브레이션 -->
  {#if activeTab === 'params'}
    <section class="card">
      <div class="card-head">
        <h2>캘리브레이션 단계 제어 & EEPROM 관리</h2>
        <span class="tag">1:1:1 양방향 LUT 자동 저장</span>
      </div>
      <div class="btn-grid">
        <button class="btn btn-accent btn-full" disabled={!boardConnected || isCalibrating} on:click={() => sendCmd('restart_calib')}>
          🔄 전체 캘리브레이션 처음부터 다시 시작 (1단계 영점 대기)
        </button>
        <button class="btn" disabled={!boardConnected || isCalibrating} on:click={() => sendCmd('goto_stage', { stage: 0 })}>
          ⚖️ [1단계] 영점 저장 대기
        </button>
        <button class="btn" disabled={!boardConnected || isCalibrating || isSingleMotor} on:click={() => sendCmd('goto_stage', { stage: 1 })}>
          🦾 [2단계] 2번 모터 한계 탐색 (0.5초/1°)
        </button>
        <button class="btn" disabled={!boardConnected || isCalibrating} on:click={() => sendCmd('goto_stage', { stage: 2 })}>
          🦾 [3단계] 1번 모터 한계 탐색 (0.5초/1°)
        </button>
        <button class="btn" disabled={!boardConnected || isCalibrating} on:click={() => sendCmd('goto_stage', { stage: 3 })}>
          🦶 [4단계] 1번 FSR 캘리브레이션
        </button>
        <button class="btn" disabled={!boardConnected || isCalibrating || isSingleMotor} on:click={() => sendCmd('goto_stage', { stage: 4 })}>
          🦶 [5단계] 2번 FSR 캘리브레이션
        </button>
        <button class="btn btn-primary" disabled={!boardConnected || isCalibrating || !nvsReady} on:click={() => sendCmd('use_saved_nvs')}>
          ⚡ [6단계] 실행 대기로 이동
        </button>
        <button class="btn btn-primary btn-full" disabled={!boardConnected || isCalibrating} on:click={() => sendCmd('save_nvs')}>
          💾 모든 파라미터 및 1:1:1 LUT EEPROM 영구 저장
        </button>
      </div>
    </section>

    <section class="card">
      <div class="card-head">
        <h2>지수함수 토크 제어 & 전향 간섭 보상 파라미터</h2>
        <span class="tag">조절 즉시 실시간 반영</span>
      </div>

      <div class="curve-preview-wrap">
        <div class="curve-caption">
          📈 <strong>서보 오차(0°~180°)에 따른 주기당 변화량(α) 곡선</strong>
          (요구치 <span>{stallSafeDemand}</span>° 시 <strong class="ok">+{safeAlphaPreview}°</strong>)
        </div>
        <canvas bind:this={expCurveCanvas} width="460" height="170"></canvas>
      </div>

      <div class="control-group">
        <div class="control-header">
          <span>1. 발 압력 EMA 필터 계수 (ema_alpha)</span>
          <strong class="param-badge">{emaAlpha.toFixed(2)}</strong>
        </div>
        <div class="slider-row">
          <input type="range" min="0.05" max="0.95" step="0.05" bind:value={emaAlpha} on:change={() => sendCmd('set_alpha', { val: emaAlpha })} />
          <input type="number" min="0.05" max="0.95" step="0.05" bind:value={emaAlpha} on:change={() => sendCmd('set_alpha', { val: emaAlpha })} />
        </div>
      </div>

      <div class="control-group">
        <div class="control-header">
          <span>2. 지수함수 최대 변화량 제한 (max_step_alpha)</span>
          <strong class="param-badge">{maxStepAlpha.toFixed(1)}°</strong>
        </div>
        <div class="slider-row">
          <input type="range" min="5" max="70" step="1" bind:value={maxStepAlpha} on:change={() => sendCmd('set_max_step', { val: maxStepAlpha })} />
          <input type="number" min="5" max="70" step="1" bind:value={maxStepAlpha} on:change={() => sendCmd('set_max_step', { val: maxStepAlpha })} />
        </div>
      </div>

      <div class="control-group">
        <div class="control-header">
          <span>3. 지수함수 곡률 상수 (exp_curve_k)</span>
          <strong class="param-badge">{expCurveK.toFixed(2)}</strong>
        </div>
        <div class="slider-row">
          <input type="range" min="0.1" max="6.0" step="0.1" bind:value={expCurveK} on:change={() => sendCmd('set_exp_k', { val: expCurveK })} />
          <input type="number" min="0.1" max="6.0" step="0.1" bind:value={expCurveK} on:change={() => sendCmd('set_exp_k', { val: expCurveK })} />
        </div>
      </div>

      <div class="control-group">
        <div class="control-header">
          <span>4. 3번 마디 전향 교차 결합 보상 계수 (γ)</span>
          <strong class="param-badge">{couplingGamma.toFixed(2)}</strong>
        </div>
        <div class="slider-row">
          <input type="range" min="0.00" max="0.60" step="0.02" bind:value={couplingGamma} on:change={() => sendCmd('set_gamma', { val: couplingGamma })} />
          <input type="number" min="0.00" max="0.60" step="0.02" bind:value={couplingGamma} on:change={() => sendCmd('set_gamma', { val: couplingGamma })} />
        </div>
      </div>

      <div class="control-group">
        <div class="control-header">
          <span>5. 과부하(Stall) 보호 설정</span>
          <strong class="param-badge">감지 {stallCutoffDemand}° → 제한 {stallSafeDemand}° ({Number(stallProtectSec).toFixed(1)}초)</strong>
        </div>
        <div class="stall-rows">
          <div class="slider-row">
            <span class="sub-lbl">안전 제한 각도 (°):</span>
            <input type="range" min="50" max="170" step="5" bind:value={stallSafeDemand} on:change={handleStallChange} />
            <input type="number" min="50" max="170" step="5" bind:value={stallSafeDemand} on:change={handleStallChange} />
          </div>
          <div class="slider-row">
            <span class="sub-lbl">감지 커트라인 (°):</span>
            <input type="range" min="60" max="180" step="5" bind:value={stallCutoffDemand} on:change={handleStallChange} />
            <input type="number" min="60" max="180" step="5" bind:value={stallCutoffDemand} on:change={handleStallChange} />
          </div>
          <div class="slider-row">
            <span class="sub-lbl">제한 발동 시간 (초):</span>
            <input type="range" min="1.0" max="15.0" step="0.5" bind:value={stallProtectSec} on:change={handleStallChange} />
            <input type="number" min="1.0" max="15.0" step="0.5" bind:value={stallProtectSec} on:change={handleStallChange} />
          </div>
        </div>
      </div>
    </section>
  {/if}

  <!-- [탭 3] 시스템 터미널 -->
  {#if activeTab === 'terminal'}
    <section class="card">
      <div class="card-head">
        <h2>실시간 시스템 메시지 & 시리얼 터미널</h2>
        <div class="term-actions">
          <label class="auto-scroll-lbl">
            <input type="checkbox" bind:checked={autoScroll} /> 자동 스크롤
          </label>
          <button class="btn" style="padding:4px 10px; font-size:0.75rem;" on:click={clearLogs}>로그 지우기</button>
        </div>
      </div>
      <div class="terminal-box" bind:this={terminalEl}>
        {#each logs as item}
          <div class="log-line">
            <span class="time">[{item.time}]</span>
            <span class="lvl {item.level}">[{item.level.toUpperCase()}]</span>
            <span>{item.msg}</span>
          </div>
        {/each}
      </div>
      <div class="cmd-row">
        <input class="cmd-input" bind:value={manualCmd} placeholder='수동 명령 입력 (예: confirm_boot, restart_calib, use_saved_nvs, get_config, save_nvs)' on:keydown={(e) => e.key === 'Enter' && sendManualCommand()} />
        <button class="btn btn-primary" on:click={sendManualCommand}>전송</button>
      </div>
    </section>
  {/if}
</main>

<!-- 하단 상시 미니 로그 바 -->
<div class="bottom-log-bar" role="button" tabindex="0" on:click={() => activeTab = 'terminal'} on:keydown={(e) => e.key === 'Enter' && (activeTab = 'terminal')} title="클릭하면 시스템 터미널 탭으로 이동합니다">
  <div class="bottom-log-content">
    <span class="primary" style="font-weight:700;">[터미널]</span>
    <span class="bottom-log-msg">{lastLogText}</span>
  </div>
  <span class="primary" style="font-size:0.74rem; flex-shrink:0;">전체 로그 보기 ▲</span>
</div>

<style>
  :global(body) { background: #0b1120; color: #f8fafc; margin: 0; padding: 14px; padding-bottom: 64px; font-family: -apple-system, BlinkMacSystemFont, "Segoe UI", Roboto, "Noto Sans KR", sans-serif; }
  .container { max-width: 840px; margin: 0 auto; display: flex; flex-direction: column; gap: 12px; }
  header { background: #1e293b; border: 1px solid #334155; border-radius: 12px; padding: 14px 16px; display: flex; justify-content: space-between; align-items: center; flex-wrap: wrap; gap: 10px; }
  h1 { font-size: 1.15rem; color: #38bdf8; margin: 0; }
  .subtitle { font-size: 0.76rem; color: #94a3b8; margin: 2px 0 0 0; }
  .header-right { display: flex; align-items: center; gap: 8px; flex-wrap: wrap; }
  .status-badge { display: flex; align-items: center; gap: 6px; font-size: 0.8rem; padding: 5px 10px; border-radius: 999px; background: #0f172a; border: 1px solid #334155; }
  .status-dot { width: 8px; height: 8px; border-radius: 50%; background: #ef4444; }
  .status-dot.online { background: #10b981; box-shadow: 0 0 8px #10b981; }
  .status-dot.sim { background: #f59e0b; box-shadow: 0 0 8px #f59e0b; }

  .stepper { display: flex; gap: 6px; background: #1e293b; border: 1px solid #334155; border-radius: 10px; padding: 8px 10px; overflow-x: auto; }
  .step-item { flex: 1; min-width: 82px; display: flex; align-items: center; gap: 6px; font-size: 0.73rem; color: #64748b; padding: 5px 8px; border-radius: 8px; background: #0f172a; border: 1px solid transparent; white-space: nowrap; }
  .step-item.active { color: #f8fafc; border-color: #38bdf8; background: rgba(56, 189, 248, 0.14); font-weight: 700; }
  .step-item.done { color: #10b981; border-color: rgba(16, 185, 129, 0.35); }
  .step-dot { width: 14px; height: 14px; border-radius: 50%; background: #334155; display: flex; align-items: center; justify-content: center; font-size: 0.65rem; flex-shrink: 0; }
  .step-item.active .step-dot { background: #38bdf8; color: #0b1120; }
  .step-item.done .step-dot { background: #10b981; color: #0b1120; font-weight: 900; }

  .quick-grid { display: grid; grid-template-columns: repeat(4, 1fr); gap: 8px; }
  @media (max-width: 600px) { .quick-grid { grid-template-columns: repeat(2, 1fr); } }
  .pill { background: #1e293b; border: 1px solid #334155; border-radius: 10px; padding: 10px 12px; display: flex; justify-content: space-between; align-items: center; font-size: 0.8rem; }
  .ok { color: #10b981; }
  .warn { color: #f59e0b; }
  .danger { color: #ef4444; }
  .primary { color: #38bdf8; }

  .tab-nav { display: flex; background: #0f172a; border: 1px solid #334155; border-radius: 10px; padding: 4px; gap: 4px; }
  .tab-btn { flex: 1; padding: 10px 8px; border: none; background: transparent; color: #94a3b8; font-weight: 700; border-radius: 8px; cursor: pointer; display: flex; justify-content: center; align-items: center; gap: 6px; }
  .tab-btn.active { background: #38bdf8; color: #0b1120; }
  .tab-badge { font-size: 0.7rem; padding: 1px 6px; border-radius: 999px; background: rgba(15, 23, 42, 0.25); color: inherit; }

  .motor-grid { display: grid; grid-template-columns: 1fr 1fr; gap: 12px; }
  @media (max-width: 680px) { .motor-grid { grid-template-columns: 1fr; } }
  .card { background: #1e293b; border: 1px solid #334155; border-radius: 12px; padding: 16px; }
  .dimmed { opacity: 0.52; }
  .card-head { display: flex; justify-content: space-between; align-items: center; margin-bottom: 12px; padding-bottom: 8px; border-bottom: 1px solid #334155; }
  .card-head h2 { font-size: 0.95rem; margin: 0; }
  .tag { font-size: 0.72rem; background: #0f172a; padding: 3px 8px; border-radius: 6px; border: 1px solid #334155; }
  .single-notice { margin-bottom: 10px; padding: 8px 10px; border-radius: 8px; background: rgba(245, 158, 11, 0.12); border: 1px solid rgba(245, 158, 11, 0.35); color: #f59e0b; font-size: 0.76rem; font-weight: 600; }

  .metric-grid { display: grid; grid-template-columns: 1fr 1fr; gap: 8px; margin-bottom: 10px; }
  .metric-box { background: #0f172a; border-radius: 8px; padding: 10px; text-align: center; }
  .highlight-span { grid-column: span 2; display: flex; justify-content: space-around; align-items: center; background: rgba(56, 189, 248, 0.08); border: 1px solid rgba(56, 189, 248, 0.3); }
  .v-sep { height: 36px; width: 1px; background: #334155; }
  .label { font-size: 0.72rem; color: #94a3b8; }
  .val { font-size: 1.4rem; font-weight: 800; color: #38bdf8; margin: 3px 0; }
  .val.green { color: #10b981; }
  .val.warn { color: #f59e0b; }
  .val.purple { color: #a855f7; }
  .sub { font-size: 0.7rem; color: #94a3b8; }
  .sub.adc-sub { font-family: "Consolas", "Monaco", monospace; font-size: 0.68rem; color: #38bdf8; opacity: 0.9; margin-top: 3px; }
  .sub.adc-sub.adc-err { color: #ef4444; font-weight: 700; opacity: 1; }

  .range-info { display: flex; justify-content: space-between; font-size: 0.74rem; color: #94a3b8; margin-bottom: 4px; }
  .bar-bg { width: 100%; height: 10px; background: #0f172a; border-radius: 5px; overflow: hidden; position: relative; border: 1px solid rgba(255, 255, 255, 0.06); }
  .bar-fill.green { height: 100%; background: #10b981; transition: width 0.08s ease; }
  .range-window { position: absolute; top: 0; bottom: 0; background: rgba(16, 185, 129, 0.18); border-left: 2px solid #10b981; border-right: 2px solid #10b981; }
  .marker-dot { position: absolute; top: -1px; width: 4px; height: 12px; background: #fff; border-radius: 2px; transform: translateX(-50%); transition: left 0.08s ease; }

  .sim-panel { background: rgba(56, 189, 248, 0.06); border: 1px dashed #38bdf8; border-radius: 10px; padding: 12px 14px; }
  .sim-head { display: flex; justify-content: space-between; align-items: center; margin-bottom: 8px; flex-wrap: wrap; gap: 6px; }
  .sim-title { font-size: 0.84rem; font-weight: 700; color: #38bdf8; }
  .sim-chk { font-size: 0.78rem; color: #94a3b8; cursor: pointer; }

  .curve-preview-wrap { display: flex; flex-direction: column; align-items: center; background: #0f172a; border: 1px solid #334155; border-radius: 10px; padding: 12px; margin-bottom: 12px; }
  .curve-caption { font-size: 0.78rem; color: #94a3b8; margin-bottom: 6px; text-align: center; }
  canvas { width: 100%; max-width: 460px; height: 170px; background: #0b1120; border-radius: 8px; border: 1px solid rgba(255, 255, 255, 0.07); }

  .control-group { background: #0f172a; border: 1px solid #334155; border-radius: 10px; padding: 12px 14px; margin-bottom: 10px; }
  .control-header { display: flex; justify-content: space-between; align-items: center; font-size: 0.86rem; font-weight: 700; margin-bottom: 6px; }
  .param-badge { font-size: 0.84rem; font-weight: 800; color: #38bdf8; background: rgba(56, 189, 248, 0.15); padding: 2px 10px; border-radius: 6px; }
  .slider-row { display: flex; align-items: center; gap: 10px; }
  .stall-rows { display: flex; flex-direction: column; gap: 8px; margin-top: 6px; }
  .sub-lbl { font-size: 0.78rem; width: 130px; color: #94a3b8; flex-shrink: 0; }
  input[type=range] { flex: 1; accent-color: #38bdf8; cursor: pointer; height: 6px; }
  input[type=number] { width: 74px; background: #1e293b; border: 1px solid #334155; color: #f8fafc; padding: 5px 8px; border-radius: 6px; font-size: 0.82rem; font-weight: 700; text-align: center; }

  .btn-grid { display: grid; grid-template-columns: 1fr 1fr; gap: 10px; margin-top: 4px; }
  .btn { padding: 9px 13px; border: none; border-radius: 8px; font-size: 0.82rem; font-weight: 700; cursor: pointer; background: #334155; color: #f8fafc; }
  .btn:disabled { opacity: 0.45; cursor: not-allowed; }
  .btn-primary { background: #38bdf8; color: #0b1120; }
  .btn-accent { background: #10b981; color: #0b1120; }
  .btn-warn { background: #f59e0b; color: #0b1120; }
  .btn-danger { background: #ef4444; color: #ffffff; }
  .btn-full { grid-column: span 2; }

  .term-actions { display: flex; gap: 8px; align-items: center; }
  .auto-scroll-lbl { font-size: 0.76rem; color: #94a3b8; cursor: pointer; }
  .terminal-box { background: #050811; border: 1px solid #334155; border-radius: 8px; height: 340px; overflow-y: auto; padding: 10px; font-family: "Consolas", "Monaco", monospace; font-size: 0.8rem; line-height: 1.5; }
  .log-line { margin-bottom: 4px; word-break: break-all; }
  .time { color: #64748b; margin-right: 6px; }
  .lvl.info { color: #38bdf8; font-weight: bold; margin-right: 6px; }
  .lvl.warn { color: #f59e0b; font-weight: bold; margin-right: 6px; }
  .lvl.err { color: #ef4444; font-weight: bold; margin-right: 6px; }
  .lvl.calib { color: #10b981; font-weight: bold; margin-right: 6px; }
  .lvl.serial { color: #94a3b8; font-weight: bold; margin-right: 6px; }
  .cmd-row { display: flex; gap: 8px; margin-top: 10px; }
  .cmd-input { flex: 1; background: #0f172a; border: 1px solid #334155; color: #f8fafc; padding: 8px 12px; border-radius: 8px; font-family: monospace; }

  .bottom-log-bar { position: fixed; bottom: 0; left: 0; right: 0; background: rgba(15, 23, 42, 0.95); backdrop-filter: blur(6px); border-top: 1px solid #334155; padding: 8px 16px; display: flex; justify-content: space-between; align-items: center; font-size: 0.78rem; cursor: pointer; z-index: 50; }
  .bottom-log-content { display: flex; align-items: center; gap: 8px; overflow: hidden; white-space: nowrap; text-overflow: ellipsis; font-family: monospace; }
  .bottom-log-msg { color: #94a3b8; overflow: hidden; text-overflow: ellipsis; }

  .calib-banner { display: flex; flex-direction: column; gap: 4px; border-radius: 10px; padding: 12px 14px; border: 1.5px solid #38bdf8; background: rgba(56, 189, 248, 0.14); }
  .calib-banner.waiting { border-color: #f59e0b; background: rgba(245, 158, 11, 0.14); animation: pulseWarn 1.6s infinite ease-in-out; }
  .calib-banner-row { display: flex; justify-content: space-between; align-items: center; gap: 10px; flex-wrap: wrap; }
  .calib-banner-title { font-size: 0.9rem; font-weight: 800; color: #f8fafc; }
  .calib-banner-sub { font-size: 0.76rem; color: #cbd5e1; margin-top: 2px; }
  .banner-actions { display: flex; gap: 8px; flex-wrap: wrap; flex-shrink: 0; }
  @keyframes pulseWarn {
    0%, 100% { box-shadow: 0 0 0 rgba(245, 158, 11, 0); }
    50% { box-shadow: 0 0 14px rgba(245, 158, 11, 0.35); }
  }
</style>
