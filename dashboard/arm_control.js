// interactive robotic arm control widget: workspace drag-a-dot, velocity joystick, presets, and numeric inputs
(function () {
    'use strict';

    // arm geometry matching rover_description/config/arm_config.yaml (base_link frame, meters)
    const ARM = {
        shX: 0.35, shZ: 0.22, l1: 0.45, l2: 0.54,
        rMin: 0.091, rMax: 0.989,
        boxes: [
            { name: 'chassis', minX: -0.40, maxX: 0.32, minZ: -0.10, maxZ: 0.24, color: 'rgba(245,158,11,0.22)', stroke: '#f59e0b' },
            { name: 'lidar',   minX: -0.15, maxX: 0.15, minZ:  0.24, maxZ: 0.58, color: 'rgba(168,85,247,0.22)', stroke: '#a855f7' },
        ],
        view: { minX: -0.46, maxX: 1.48, minZ: -0.20, maxZ: 1.23 },  // 1:1 aspect ratio for 460x340 canvas
    };

    const pubs = { preset: null, target: null, jog: null, joint: null, estop: null, mobTarget: null, mobPose: null, mobCancel: null };
    const subs = { status: null, hwState: null, hwTelem: null, mobStatus: null };
    let estopActive = false;  // what the arm reports in /arm/status, never what this page last sent
    let statusMs = 0;  // when that report came in
    let estopSinceMs = 0;  // when it first reported the E-stop
    const STATUS_FRESH_MS = 1000;  // /arm/status comes at 10 Hz; an older report can't be used to release the E-stop
    const RELEASE_DELAY_MS = 1000;  // hammering the button must not stop and then release
    const MOBILE_STATUS_TIMEOUT_MS = 1500;  // /arm/mobile_status publishes at 5 Hz; mark offline if node stops
    let lastMobileStatusMs = 0;  // timestamp of newest /arm/mobile_status message
    let mobileWatchdogTimer = null;
    let currentQ = { shoulder_pitch: -1.396, elbow_pitch: 2.182, wrist_roll: 0.0, gripper: 0.0 };  // stowed default
    let targetXZ = { x: 0.95, z: 0.35 };  // draggable workspace target in base_link (m)
    let wsDragging = false;
    let lastTargetSentMs = 0;

    // virtual joystick state (normalized -1..1 for X forward/back and Z up/down)
    let joyDragging = false;
    let joyVec = { x: 0.0, z: 0.0 };
    let joyTimer = null;
    const JOY_MAX_VEL = 0.25;  // max Cartesian jog speed (m/s)

    // gamepad arm-mode state (locks out wheel driving in app.js when active)
    window.armGamepadActive = false;
    let gpTimer = null;
    let gpPrevBtns = null;  // previous button states for edge-triggered presets/E-stop, null = not read yet
    let gpWasMoving = false;  // sends one zero-twist when sticks return to deadzone

    const $ = (id) => document.getElementById(id);

    function setBadge(id, text, color) {
        const el = $(id);
        if (!el) return;
        el.textContent = text;
        el.style.color = color;
        el.style.borderColor = color;
    }

    function publishTarget(x, z) {
        targetXZ = { x: Number(x), z: Number(z) };
        if ($('arm-num-x')) $('arm-num-x').value = targetXZ.x.toFixed(2);
        if ($('arm-num-z')) $('arm-num-z').value = targetXZ.z.toFixed(2);
        drawWorkspace();
        if (pubs.target) {
            pubs.target.publish(new ROSLIB.Message({ x: targetXZ.x, y: 0.0, z: targetXZ.z }));
        }
    }

    function publishJoints(qMap) {
        if (!pubs.joint) return;
        const names = Object.keys(qMap);
        pubs.joint.publish(new ROSLIB.Message({
            name: names,
            position: names.map((n) => qMap[n]),
            velocity: [],
            effort: [],
        }));
    }

    function publishJog(vx, vz, vRoll = 0.0, vGrip = 0.0) {
        if (!pubs.jog) return;
        pubs.jog.publish(new ROSLIB.Message({
            linear: { x: vx, y: 0.0, z: vz },
            angular: { x: vRoll, y: vGrip, z: 0.0 },
        }));
    }

    // stops the arm unless it just told us it is stopped already; only then the press releases it
    function toggleEstop() {
        const now = Date.now();
        const release = estopActive && now - statusMs < STATUS_FRESH_MS && now - estopSinceMs > RELEASE_DELAY_MS;
        if (pubs.estop) pubs.estop.publish(new ROSLIB.Message({ data: !release }));
    }

    function showEstop(active) {
        statusMs = Date.now();
        if (active && !estopActive) estopSinceMs = statusMs;
        estopActive = active;
        const estopBtn = $('btn-arm-estop');
        if (estopBtn) estopBtn.textContent = active ? 'CLEAR ARM E-STOP' : 'ARM E-STOP';
    }

    // --- live per-joint motor health strip (/arm/hw_telemetry) ---
    function renderMotorTelemetry(data) {
        const wdOk = Boolean(data.watchdog_ok && data.cmd_fresh !== false);
        const backend = String(data.backend || 'sim').toUpperCase();
        setBadge('arm-wd-badge', wdOk ? `OK (${backend})` : `HOLD (${backend})`, wdOk ? '#22c55e' : '#f59e0b');
        if (typeof data.hw_armed === 'boolean') {
            setBadge('arm-hw-armed-badge', data.hw_armed ? 'ARMED' : 'DISARMED', data.hw_armed ? '#22c55e' : '#ef4444');
        } else {
            setBadge('arm-hw-armed-badge', (backend === 'MOCK_SIM' || backend === 'GAZEBO') ? 'SIM' : 'N/A', '#38bdf8');
        }
        const grid = $('arm-motor-health-grid');
        const joints = data.joints || {};
        const names = Object.keys(joints);
        if (!grid || names.length === 0) return;
        grid.innerHTML = '';
        for (const name of names) {
            const j = joints[name] || {};
            const temp = Number(j.temp ?? 0);
            const curr = Number(j.c ?? 0);
            const err = Number(j.err ?? 0);
            const offline = j.online === false;  // motor stopped answering, everything else is its last known value
            const posTxt = j.p === null || j.p === undefined ? '--' : name === 'gripper' ? `${(Number(j.p ?? 0) * 100).toFixed(1)} cm` : `${(Number(j.p ?? 0) * 180 / Math.PI).toFixed(1)}°`;
            const tempColor = temp >= 70 ? '#ef4444' : (temp >= 55 ? '#f59e0b' : '#22c55e');
            const bad = offline || err !== 0;
            const errColor = bad ? '#ef4444' : '#22c55e';
            const card = document.createElement('div');
            card.className = 'glass-panel';
            card.style.cssText = `padding: 6px 10px; border-left: 3px solid ${bad ? '#ef4444' : tempColor}; display: flex; flex-direction: column; gap: 2px;`;
            card.innerHTML =
                `<div style="display:flex;justify-content:space-between;"><strong style="color:#e2e8f0;">${name}</strong><span style="color:${errColor};font-weight:bold;">${offline ? 'NO REPLY' : (err !== 0 ? `ERR ${err}` : 'OK')}</span></div>` +
                `<div style="display:flex;justify-content:space-between;color:#94a3b8;"><span>pos ${posTxt}</span><span>${curr.toFixed(1)} A</span><span style="color:${tempColor};">${temp.toFixed(0)}°C</span></div>`;
            grid.appendChild(card);
        }
    }

    // --- USB gamepad arm mode (locks out wheel drive in app.js while active) ---
    function pollArmGamepad() {
        if (!window.armGamepadActive || !navigator.getGamepads) return;
        const pads = navigator.getGamepads();
        let gp = null;
        for (let i = 0; i < pads.length; i++) { if (pads[i] && pads[i].connected) { gp = pads[i]; break; } }
        if (!gp) {
            gpPrevBtns = null;
            if (gpWasMoving) { publishJog(0, 0, 0, 0); gpWasMoving = false; }
            return;
        }
        const dz = (v) => (Math.abs(v) < 0.12 ? 0.0 : v);
        const vx = -dz(gp.axes[1] || 0) * JOY_MAX_VEL;      // L-Stick Y up -> claw +X forward
        const vz = -dz(gp.axes[3] || 0) * JOY_MAX_VEL;      // R-Stick Y up -> claw +Z up
        const vRoll = dz(gp.axes[2] || 0) * 1.2;            // R-Stick X -> wrist roll (rad/s)
        const lb = Boolean(gp.buttons[4] && gp.buttons[4].pressed);
        const rb = Boolean(gp.buttons[5] && gp.buttons[5].pressed);
        const vGrip = (lb ? 0.06 : 0.0) - (rb ? 0.06 : 0.0);  // LB open / RB close (m/s)
        const moving = Math.abs(vx) > 0 || Math.abs(vz) > 0 || Math.abs(vRoll) > 0 || Math.abs(vGrip) > 0;
        if (moving) {
            publishJog(vx, vz, vRoll, vGrip);
            gpWasMoving = true;
        } else if (gpWasMoving) {
            publishJog(0, 0, 0, 0);
            gpWasMoving = false;
        }
        // edge-triggered buttons: A=ready, B=ground_pickup, Y=stowed, Start=E-stop toggle
        // (a button that is already down when arm mode starts doesn't count as a press)
        if (!gpPrevBtns) gpPrevBtns = gp.buttons.map((b) => Boolean(b && b.pressed));
        const edge = (idx) => {
            const pressed = Boolean(gp.buttons[idx] && gp.buttons[idx].pressed);
            const rising = pressed && !gpPrevBtns[idx];
            gpPrevBtns[idx] = pressed;
            return rising;
        };
        if (pubs.preset) {
            if (edge(0)) pubs.preset.publish(new ROSLIB.Message({ data: 'ready' }));
            if (edge(1)) pubs.preset.publish(new ROSLIB.Message({ data: 'ground_pickup' }));
            if (edge(3)) pubs.preset.publish(new ROSLIB.Message({ data: 'stowed' }));
        }
        if (edge(9)) toggleEstop();
    }

    // --- 2D side-view workspace canvas (drag dot inside reachable ring) ---
    function worldToCanvas(x, z, w, h) {
        const v = ARM.view;
        return { cx: ((x - v.minX) / (v.maxX - v.minX)) * w, cy: h - ((z - v.minZ) / (v.maxZ - v.minZ)) * h };
    }

    function canvasToWorld(cx, cy, w, h) {
        const v = ARM.view;
        return { x: v.minX + (cx / w) * (v.maxX - v.minX), z: v.minZ + ((h - cy) / h) * (v.maxZ - v.minZ) };
    }

    function clampToAnnulus(x, z) {
        const dx = x - ARM.shX;
        const dz = z - ARM.shZ;
        const r = Math.hypot(dx, dz);
        if (r < 1e-6) return { x: ARM.shX + ARM.rMin, z: ARM.shZ };
        const re = Math.max(ARM.rMin, Math.min(ARM.rMax, r));
        return { x: ARM.shX + dx * (re / r), z: ARM.shZ + dz * (re / r) };
    }

    function drawWorkspace() {
        const canvas = $('arm-workspace-canvas');
        if (!canvas) return;
        const ctx = canvas.getContext('2d');
        const w = canvas.width;
        const h = canvas.height;
        const scaleX = w / (ARM.view.maxX - ARM.view.minX);
        const scaleZ = h / (ARM.view.maxZ - ARM.view.minZ);
        ctx.clearRect(0, 0, w, h);

        // subtle grid + ground reference line (wheels touch z = -0.15 m in base_link)
        ctx.strokeStyle = 'rgba(148,163,184,0.12)';
        ctx.lineWidth = 1;
        for (let gx = -0.2; gx <= 1.4; gx += 0.2) {
            const p = worldToCanvas(gx, 0, w, h);
            ctx.beginPath(); ctx.moveTo(p.cx, 0); ctx.lineTo(p.cx, h); ctx.stroke();
        }
        for (let gz = -0.2; gz <= 1.2; gz += 0.2) {
            const p = worldToCanvas(0, gz, w, h);
            ctx.beginPath(); ctx.moveTo(0, p.cy); ctx.lineTo(w, p.cy); ctx.stroke();
        }
        const ground = worldToCanvas(0, -0.15, w, h);
        ctx.strokeStyle = 'rgba(148,163,184,0.45)';
        ctx.setLineDash([4, 4]);
        ctx.beginPath(); ctx.moveTo(0, ground.cy); ctx.lineTo(w, ground.cy); ctx.stroke();
        ctx.setLineDash([]);

        // reachable annulus centered on shoulder pivot
        const sh = worldToCanvas(ARM.shX, ARM.shZ, w, h);
        ctx.save();
        ctx.beginPath();
        ctx.ellipse(sh.cx, sh.cy, ARM.rMax * scaleX, ARM.rMax * scaleZ, 0, 0, Math.PI * 2);
        ctx.ellipse(sh.cx, sh.cy, ARM.rMin * scaleX, ARM.rMin * scaleZ, 0, 0, Math.PI * 2, true);
        ctx.fillStyle = 'rgba(56,189,248,0.11)';
        ctx.fill('evenodd');
        ctx.strokeStyle = 'rgba(56,189,248,0.55)';
        ctx.lineWidth = 1.5;
        ctx.beginPath();
        ctx.ellipse(sh.cx, sh.cy, ARM.rMax * scaleX, ARM.rMax * scaleZ, 0, 0, Math.PI * 2);
        ctx.stroke();
        ctx.restore();

        // keep-out boxes (chassis and Unitree L2 LiDAR)
        for (const b of ARM.boxes) {
            const tl = worldToCanvas(b.minX, b.maxZ, w, h);
            const br = worldToCanvas(b.maxX, b.minZ, w, h);
            ctx.fillStyle = b.color;
            ctx.strokeStyle = b.stroke;
            ctx.lineWidth = 1.2;
            ctx.fillRect(tl.cx, tl.cy, br.cx - tl.cx, br.cy - tl.cy);
            ctx.strokeRect(tl.cx, tl.cy, br.cx - tl.cx, br.cy - tl.cy);
            ctx.fillStyle = b.stroke;
            ctx.font = '10px monospace';
            ctx.fillText(b.name.toUpperCase(), tl.cx + 4, tl.cy + 12);
        }

        // live 2-link arm stick figure from measured /arm/hw_state (+Y pitch: - tilts up)
        const q1 = currentQ.shoulder_pitch || 0.0;
        const q2 = currentQ.elbow_pitch || 0.0;
        const elX = ARM.shX + ARM.l1 * Math.cos(q1);
        const elZ = ARM.shZ - ARM.l1 * Math.sin(q1);
        const tipX = elX + ARM.l2 * Math.cos(q1 + q2);
        const tipZ = elZ - ARM.l2 * Math.sin(q1 + q2);
        const el = worldToCanvas(elX, elZ, w, h);
        const tip = worldToCanvas(tipX, tipZ, w, h);

        ctx.strokeStyle = '#38bdf8';
        ctx.lineWidth = 4;
        ctx.lineCap = 'round';
        ctx.beginPath(); ctx.moveTo(sh.cx, sh.cy); ctx.lineTo(el.cx, el.cy); ctx.lineTo(tip.cx, tip.cy); ctx.stroke();
        for (const pt of [sh, el, tip]) {
            ctx.fillStyle = pt === tip ? '#22c55e' : '#e2e8f0';
            ctx.beginPath(); ctx.arc(pt.cx, pt.cy, pt === tip ? 5 : 4, 0, Math.PI * 2); ctx.fill();
        }

        // draggable target dot
        const tgt = worldToCanvas(targetXZ.x, targetXZ.z, w, h);
        ctx.strokeStyle = wsDragging ? '#fbbf24' : '#f59e0b';
        ctx.fillStyle = wsDragging ? 'rgba(251,191,36,0.45)' : 'rgba(245,158,11,0.3)';
        ctx.lineWidth = 2;
        ctx.beginPath(); ctx.arc(tgt.cx, tgt.cy, wsDragging ? 10 : 8, 0, Math.PI * 2); ctx.fill(); ctx.stroke();
        ctx.fillStyle = '#fef08a';
        ctx.beginPath(); ctx.arc(tgt.cx, tgt.cy, 3, 0, Math.PI * 2); ctx.fill();

        ctx.fillStyle = '#94a3b8';
        ctx.font = '10px monospace';
        ctx.fillText('SIDE VIEW (X fwd, Z up) — drag amber dot to move claw', 8, h - 8);
    }

    // --- virtual velocity joystick canvas ---
    function drawJoystick() {
        const canvas = $('arm-joy-canvas');
        if (!canvas) return;
        const ctx = canvas.getContext('2d');
        const w = canvas.width;
        const h = canvas.height;
        const cx = w / 2;
        const cy = h / 2;
        const rad = Math.min(w, h) * 0.42;
        ctx.clearRect(0, 0, w, h);

        ctx.beginPath(); ctx.arc(cx, cy, rad, 0, Math.PI * 2);
        ctx.fillStyle = 'rgba(15,23,42,0.85)'; ctx.fill();
        ctx.strokeStyle = joyDragging ? '#38bdf8' : 'rgba(148,163,184,0.45)'; ctx.lineWidth = 2; ctx.stroke();

        ctx.strokeStyle = 'rgba(148,163,184,0.25)'; ctx.lineWidth = 1;
        ctx.beginPath(); ctx.moveTo(cx - rad, cy); ctx.lineTo(cx + rad, cy); ctx.moveTo(cx, cy - rad); ctx.lineTo(cx, cy + rad); ctx.stroke();

        ctx.fillStyle = '#94a3b8'; ctx.font = '10px monospace'; ctx.textAlign = 'center';
        ctx.fillText('+Z UP', cx, cy - rad + 12);
        ctx.fillText('-Z DN', cx, cy + rad - 5);
        ctx.fillText('-X', cx - rad + 12, cy + 3);
        ctx.fillText('+X', cx + rad - 12, cy + 3);
        ctx.textAlign = 'left';

        const hx = cx + joyVec.x * (rad - 14);
        const hy = cy - joyVec.z * (rad - 14);
        ctx.strokeStyle = '#38bdf8'; ctx.lineWidth = 2;
        ctx.beginPath(); ctx.moveTo(cx, cy); ctx.lineTo(hx, hy); ctx.stroke();
        ctx.beginPath(); ctx.arc(hx, hy, 14, 0, Math.PI * 2);
        ctx.fillStyle = joyDragging ? 'rgba(56,189,248,0.75)' : 'rgba(56,189,248,0.35)'; ctx.fill();
        ctx.strokeStyle = '#7dd3fc'; ctx.stroke();
    }

    function bindDomEvents() {
        const ws = $('arm-workspace-canvas');
        if (ws && !ws.dataset.bound) {
            ws.dataset.bound = '1';
            const updateFromEvent = (e, forceSend) => {
                const rect = ws.getBoundingClientRect();
                const cx = ((e.clientX - rect.left) / rect.width) * ws.width;
                const cy = ((e.clientY - rect.top) / rect.height) * ws.height;
                const pt = clampToAnnulus(canvasToWorld(cx, cy, ws.width, ws.height).x, canvasToWorld(cx, cy, ws.width, ws.height).z);
                const now = Date.now();
                if (forceSend || (now - lastTargetSentMs) >= 65) {
                    lastTargetSentMs = now;
                    publishTarget(pt.x, pt.z);
                } else {
                    targetXZ = pt;
                    drawWorkspace();
                }
            };
            ws.addEventListener('pointerdown', (e) => { wsDragging = true; ws.setPointerCapture(e.pointerId); updateFromEvent(e, true); });
            ws.addEventListener('pointermove', (e) => { if (wsDragging) updateFromEvent(e, false); });
            const endWs = (e) => { if (wsDragging) { wsDragging = false; updateFromEvent(e, true); drawWorkspace(); } };
            ws.addEventListener('pointerup', endWs);
            ws.addEventListener('pointercancel', endWs);
        }

        const joy = $('arm-joy-canvas');
        if (joy && !joy.dataset.bound) {
            joy.dataset.bound = '1';
            const updateJoy = (e) => {
                const rect = joy.getBoundingClientRect();
                const dx = ((e.clientX - rect.left) / rect.width) * joy.width - joy.width / 2;
                const dy = ((e.clientY - rect.top) / rect.height) * joy.height - joy.height / 2;
                const maxR = Math.min(joy.width, joy.height) * 0.42 - 14;
                const dist = Math.hypot(dx, dy);
                const scale = dist > maxR ? maxR / dist : 1.0;
                joyVec = { x: (dx * scale) / maxR, z: (-dy * scale) / maxR };
                drawJoystick();
            };
            joy.addEventListener('pointerdown', (e) => {
                joyDragging = true; joy.setPointerCapture(e.pointerId); updateJoy(e);
                publishJog(joyVec.x * JOY_MAX_VEL, joyVec.z * JOY_MAX_VEL);
                if (!joyTimer) joyTimer = setInterval(() => { if (joyDragging) publishJog(joyVec.x * JOY_MAX_VEL, joyVec.z * JOY_MAX_VEL); }, 100);
            });
            joy.addEventListener('pointermove', (e) => { if (joyDragging) updateJoy(e); });
            const endJoy = () => {
                if (!joyDragging) return;
                joyDragging = false; joyVec = { x: 0.0, z: 0.0 };
                if (joyTimer) { clearInterval(joyTimer); joyTimer = null; }
                publishJog(0.0, 0.0);
                drawJoystick();
            };
            joy.addEventListener('pointerup', endJoy);
            joy.addEventListener('pointercancel', endJoy);
        }

        for (const [btnId, preset] of [['btn-arm-preset-stowed', 'stowed'], ['btn-arm-preset-ready', 'ready'], ['btn-arm-preset-pickup', 'ground_pickup']]) {
            const btn = $(btnId);
            if (btn && !btn.dataset.bound) {
                btn.dataset.bound = '1';
                btn.addEventListener('click', () => { if (pubs.preset) pubs.preset.publish(new ROSLIB.Message({ data: preset })); });
            }
        }
        const estopBtn = $('btn-arm-estop');
        if (estopBtn && !estopBtn.dataset.bound) {
            estopBtn.dataset.bound = '1';
            estopBtn.addEventListener('click', toggleEstop);
        }
        const gpBtn = $('btn-arm-gamepad-mode');
        if (gpBtn && !gpBtn.dataset.bound) {
            gpBtn.dataset.bound = '1';
            gpBtn.addEventListener('click', () => {
                window.armGamepadActive = !window.armGamepadActive;
                gpPrevBtns = null;
                if (!window.armGamepadActive && gpWasMoving) { publishJog(0, 0, 0, 0); gpWasMoving = false; }
                gpBtn.textContent = window.armGamepadActive ? 'GAMEPAD: ARM' : 'GAMEPAD: DRIVE';
                gpBtn.className = window.armGamepadActive ? 'neon-btn-amber' : 'neon-btn-blue';
            });
        }
        const goXZ = $('btn-arm-go-xz');
        if (goXZ && !goXZ.dataset.bound) {
            goXZ.dataset.bound = '1';
            goXZ.addEventListener('click', () => {
                const x = parseFloat($('arm-num-x').value);
                const z = parseFloat($('arm-num-z').value);
                if (Number.isFinite(x) && Number.isFinite(z)) publishTarget(x, z);
            });
        }
        const goJoints = $('btn-arm-send-joints');
        if (goJoints && !goJoints.dataset.bound) {
            goJoints.dataset.bound = '1';
            goJoints.addEventListener('click', () => {
                const d2r = Math.PI / 180.0;
                const sh = parseFloat($('arm-num-sh').value);
                const el = parseFloat($('arm-num-el').value);
                const wr = parseFloat($('arm-num-wr').value);
                const gr = parseFloat($('arm-num-gr').value) / 100.0;
                const q = {};
                if (Number.isFinite(sh)) q.shoulder_pitch = sh * d2r;
                if (Number.isFinite(el)) q.elbow_pitch = el * d2r;
                if (Number.isFinite(wr)) q.wrist_roll = wr * d2r;
                if (Number.isFinite(gr)) q.gripper = Math.max(0.0, Math.min(0.10, gr));
                publishJoints(q);
            });
        }
        const rollSlider = $('arm-roll-slider');
        if (rollSlider && !rollSlider.dataset.bound) {
            rollSlider.dataset.bound = '1';
            rollSlider.addEventListener('input', () => {
                const deg = parseFloat(rollSlider.value);
                if ($('arm-roll-val')) $('arm-roll-val').textContent = `${deg.toFixed(0)}°`;
                if ($('arm-num-wr')) $('arm-num-wr').value = deg.toFixed(0);
                publishJoints({ wrist_roll: deg * Math.PI / 180.0 });
            });
        }
        const gripSlider = $('arm-grip-slider');
        if (gripSlider && !gripSlider.dataset.bound) {
            gripSlider.dataset.bound = '1';
            gripSlider.addEventListener('input', () => {
                const cm = parseFloat(gripSlider.value);
                if ($('arm-grip-val')) $('arm-grip-val').textContent = `${cm.toFixed(1)} cm`;
                if ($('arm-num-gr')) $('arm-num-gr').value = cm.toFixed(1);
                publishJoints({ gripper: cm / 100.0 });
            });
        }
        const mobGo = $('btn-arm-mob-go');
        if (mobGo && !mobGo.dataset.bound) {
            mobGo.dataset.bound = '1';
            mobGo.addEventListener('click', () => {
                const targetX = parseFloat($('arm-mob-x').value);
                const targetY = parseFloat($('arm-mob-y').value);
                const targetZ = parseFloat($('arm-mob-z').value);
                const frameId = ($('arm-mob-frame') && $('arm-mob-frame').value) || 'odom';
                if (!Number.isFinite(targetX) || !Number.isFinite(targetY) || !Number.isFinite(targetZ)) return;
                const yawRaw = $('arm-mob-yaw') ? $('arm-mob-yaw').value.trim() : '';
                if (yawRaw !== '') {
                    const yawDeg = parseFloat(yawRaw);
                    const rollRaw = $('arm-mob-roll') ? $('arm-mob-roll').value.trim() : '';
                    const rollDeg = rollRaw === '' ? 0.0 : parseFloat(rollRaw);
                    if (!pubs.mobPose || !Number.isFinite(yawDeg) || !Number.isFinite(rollDeg)) return;
                    // intrinsic ZYX quaternion q_z(yaw) * q_x(roll) matching mobile_manipulator_node.py
                    const halfYaw = (yawDeg * Math.PI) / 360.0;
                    const halfRoll = (rollDeg * Math.PI) / 360.0;
                    const cosYaw = Math.cos(halfYaw), sinYaw = Math.sin(halfYaw);
                    const cosRoll = Math.cos(halfRoll), sinRoll = Math.sin(halfRoll);
                    pubs.mobPose.publish(new ROSLIB.Message({
                        header: { stamp: { sec: 0, nanosec: 0 }, frame_id: frameId },
                        pose: {
                            position: { x: targetX, y: targetY, z: targetZ },
                            orientation: {
                                x: cosYaw * sinRoll,
                                y: sinYaw * sinRoll,
                                z: sinYaw * cosRoll,
                                w: cosYaw * cosRoll,
                            },
                        },
                    }));
                } else if (pubs.mobTarget) {
                    pubs.mobTarget.publish(new ROSLIB.Message({
                        header: { stamp: { sec: 0, nanosec: 0 }, frame_id: frameId },
                        point: { x: targetX, y: targetY, z: targetZ },
                    }));
                }
            });
        }
        const mobCancel = $('btn-arm-mob-cancel');
        if (mobCancel && !mobCancel.dataset.bound) {
            mobCancel.dataset.bound = '1';
            mobCancel.addEventListener('click', () => {
                if (pubs.mobCancel) pubs.mobCancel.publish(new ROSLIB.Message({ data: true }));
            });
        }
    }

    window.initArmControl = function (ros) {
        window.cleanupArmControl();
        pubs.preset    = new ROSLIB.Topic({ ros, name: '/arm/preset', messageType: 'std_msgs/msg/String' });
        pubs.target    = new ROSLIB.Topic({ ros, name: '/arm/target_pose', messageType: 'geometry_msgs/msg/Point' });
        pubs.jog       = new ROSLIB.Topic({ ros, name: '/arm/cartesian_jog', messageType: 'geometry_msgs/msg/Twist' });
        pubs.joint     = new ROSLIB.Topic({ ros, name: '/arm/joint_target', messageType: 'sensor_msgs/msg/JointState' });
        pubs.estop     = new ROSLIB.Topic({ ros, name: '/arm/estop', messageType: 'std_msgs/msg/Bool' });
        pubs.mobTarget = new ROSLIB.Topic({ ros, name: '/arm/mobile_target', messageType: 'geometry_msgs/msg/PointStamped' });
        pubs.mobPose   = new ROSLIB.Topic({ ros, name: '/arm/mobile_pose', messageType: 'geometry_msgs/msg/PoseStamped' });
        pubs.mobCancel = new ROSLIB.Topic({ ros, name: '/arm/mobile_cancel', messageType: 'std_msgs/msg/Bool' });

        subs.status = new ROSLIB.Topic({ ros, name: '/arm/status', messageType: 'std_msgs/msg/String' });
        subs.status.subscribe((msg) => {
            try {
                const st = JSON.parse(msg.data);
                showEstop(Boolean(st.estop));
                const mode = String(st.mode || 'hold').toUpperCase();
                setBadge('arm-mode-badge', mode, mode === 'TRACK' ? '#22c55e' : (mode === 'ESTOP' ? '#ef4444' : '#f59e0b'));
                setBadge('arm-keepout-badge', st.keepout_hit ? `BLOCKED: ${st.keepout_hit.toUpperCase()}` : 'CLEAR', st.keepout_hit ? '#ef4444' : '#22c55e');
                if (Array.isArray(st.tip_xyz) && $('arm-tip-readout')) {
                    $('arm-tip-readout').textContent = `tip X:${st.tip_xyz[0].toFixed(2)}m Z:${st.tip_xyz[2].toFixed(2)}m`;
                }
            } catch (_) { /* ignore malformed status json */ }
        });

        subs.hwState = new ROSLIB.Topic({ ros, name: '/arm/hw_state', messageType: 'sensor_msgs/msg/JointState' });
        subs.hwState.subscribe((msg) => {
            if (!Array.isArray(msg.name) || !Array.isArray(msg.position)) return;
            for (let i = 0; i < msg.name.length; i++) currentQ[msg.name[i]] = msg.position[i];
            drawWorkspace();
        });

        subs.hwTelem = new ROSLIB.Topic({ ros, name: '/arm/hw_telemetry', messageType: 'std_msgs/msg/String' });
        subs.hwTelem.subscribe((msg) => {
            try { renderMotorTelemetry(JSON.parse(msg.data)); } catch (_) { /* ignore malformed telemetry */ }
        });

        subs.mobStatus = new ROSLIB.Topic({ ros, name: '/arm/mobile_status', messageType: 'std_msgs/msg/String' });
        subs.mobStatus.subscribe((msg) => {
            try {
                const mobileStatus = JSON.parse(msg.data);
                lastMobileStatusMs = Date.now();
                const state = String(mobileStatus.state || 'IDLE').toUpperCase();
                const stateColor = state === 'DONE' ? '#22c55e' : (state === 'ABORTED' ? '#ef4444' : (state === 'IDLE' ? '#94a3b8' : '#38bdf8'));
                setBadge('arm-mobile-badge', state, stateColor);
                const relativeCoords = mobileStatus.rel_xyz;
                const hasValidCoords = Array.isArray(relativeCoords) && relativeCoords.length === 3 && relativeCoords.every(Number.isFinite);
                const coordText = hasValidCoords
                    ? `rel (${relativeCoords[0].toFixed(2)}, ${relativeCoords[1].toFixed(2)}, ${relativeCoords[2].toFixed(2)}) m`
                    : 'no active target';
                const orientText = Number.isFinite(mobileStatus.approach_yaw_deg)
                    ? ` | yaw ${mobileStatus.approach_yaw_deg.toFixed(0)}°${Number.isFinite(mobileStatus.wrist_roll_deg) ? ` roll ${mobileStatus.wrist_roll_deg.toFixed(0)}°` : ''}`
                    : '';
                if ($('arm-mobile-detail')) $('arm-mobile-detail').textContent = `${mobileStatus.reason || state.toLowerCase()} | ${coordText}${orientText}`;
            } catch (_) { /* ignore malformed mobile status */ }
        });
        // detect if mobile_manipulator stops publishing while rosbridge remains connected
        mobileWatchdogTimer = setInterval(() => {
            if (lastMobileStatusMs > 0 && (Date.now() - lastMobileStatusMs) > MOBILE_STATUS_TIMEOUT_MS) {
                lastMobileStatusMs = 0;
                setBadge('arm-mobile-badge', 'OFFLINE', '#94a3b8');
                if ($('arm-mobile-detail')) $('arm-mobile-detail').textContent = 'offline | mobile_manipulator not publishing';
            }
        }, 500);
        if (!gpTimer) gpTimer = setInterval(pollArmGamepad, 100);
    };

    window.cleanupArmControl = function () {
        if (joyTimer) { clearInterval(joyTimer); joyTimer = null; }
        if (gpTimer) { clearInterval(gpTimer); gpTimer = null; }
        if (mobileWatchdogTimer) { clearInterval(mobileWatchdogTimer); mobileWatchdogTimer = null; }
        lastMobileStatusMs = 0;
        for (const k of Object.keys(subs)) { if (subs[k]) { subs[k].unsubscribe(); subs[k] = null; } }
        for (const k of Object.keys(pubs)) pubs[k] = null;
        showEstop(false);
        statusMs = 0;
        setBadge('arm-mode-badge', 'OFFLINE', '#94a3b8');
        setBadge('arm-keepout-badge', '--', '#94a3b8');
        setBadge('arm-wd-badge', '--', '#94a3b8');
        setBadge('arm-hw-armed-badge', '--', '#94a3b8');
        setBadge('arm-mobile-badge', 'OFFLINE', '#94a3b8');
        if ($('arm-mobile-detail')) $('arm-mobile-detail').textContent = 'offline | connect to control mobile manipulation';
    };

    document.addEventListener('DOMContentLoaded', () => {
        bindDomEvents();
        drawWorkspace();
        drawJoystick();
    });
})();
