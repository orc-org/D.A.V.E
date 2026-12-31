// local Nav2, SLAM, traversability, and safety_stop debug panel for dashboard
(function () {
    const NAV_NODES = new Set([
        'bt_navigator', 'planner_server', 'controller_server', 'behavior_server',
        'lifecycle_manager_navigation', 'safety_stop', 'slam_odom_bridge', 'traversability_node', 'cmd_vel_mux',
    ]);
    const GOAL_STATUS = {
        0: ['UNKNOWN', '#94a3b8'], 1: ['ACCEPTED', '#38bdf8'], 2: ['NAVIGATING', '#38bdf8'],
        3: ['CANCELING', '#f59e0b'], 4: ['SUCCEEDED', '#22c55e'], 5: ['CANCELED', '#f59e0b'],
        6: ['ABORTED', '#ef4444'],
    };

    let subs = [];
    let muxResumePub = null;
    let lastMuxStatusMs = 0;
    let state = {
        odom: null, yaw: 0, roll: 0, pitch: 0, tilt: 0,
        grid: null, plan: [],
        frontColor: '#22c55e', rearColor: '#22c55e',
        navCmd: { vx: 0, wz: 0, t: 0 }, outCmd: { vx: 0, wz: 0, t: 0 },
        safetyStopped: null, slamHealthy: null,
        goalStatus: null, distRem: null, recoveries: 0, navSec: 0,
    };

    const $ = (id) => document.getElementById(id);

    function setBadge(elId, text, color) {
        const el = $(elId);
        if (!el) return;
        el.textContent = text;
        el.style.color = color;
        el.style.borderColor = color;
    }

    function quatToAngles(q) {
        const x = q.x, y = q.y, z = q.z, w = q.w;
        const sinr = 2 * (w * x + y * z), cosr = 1 - 2 * (x * x + y * y);
        const roll = Math.atan2(sinr, cosr) * 180 / Math.PI;
        const sinp = Math.max(-1, Math.min(1, 2 * (w * y - z * x)));
        const pitch = Math.asin(sinp) * 180 / Math.PI;
        const siny = 2 * (w * z + x * y), cosy = 1 - 2 * (y * y + z * z);
        const yaw = Math.atan2(siny, cosy);
        const r22 = Math.max(-1, Math.min(1, 1 - 2 * (x * x + y * y)));
        const tilt = Math.acos(r22) * 180 / Math.PI;
        return { roll, pitch, yaw, tilt };
    }

    function colorForCell(v) {
        if (v < 0 || v > 100) return '#0b1322';
        if (v === 0) return '#1e293b';
        if (v === 100) return '#e11d98';
        if (v === 99) return '#06b6d4';
        const r = Math.round(255 * (v / 98));
        const b = Math.round(255 * (1 - v / 98));
        return `rgb(${r}, 25, ${b})`;
    }

    function updateVelocityUI() {
        const now = Date.now();
        const nv = (now - state.navCmd.t < 1500) ? state.navCmd : { vx: 0, wz: 0 };
        const ov = (now - state.outCmd.t < 1500) ? state.outCmd : { vx: 0, wz: 0 };

        const setBar = (id, val, maxVal) => {
            const bar = $(id);
            if (!bar) return;
            const pct = Math.min(50, Math.abs(val) / maxVal * 50);
            bar.style.width = `${pct}%`;
            bar.style.left = val >= 0 ? '50%' : `${50 - pct}%`;
        };
        if ($('nav2-cmd-in-txt')) $('nav2-cmd-in-txt').textContent = `lin ${nv.vx.toFixed(2)} m/s | ang ${nv.wz.toFixed(2)} rad/s`;
        if ($('nav2-cmd-out-txt')) $('nav2-cmd-out-txt').textContent = `lin ${ov.vx.toFixed(2)} m/s | ang ${ov.wz.toFixed(2)} rad/s`;
        setBar('nav2-bar-in', nv.vx, 1.0);
        setBar('nav2-bar-out', ov.vx, 1.0);

        const navWantsMove = Math.abs(nv.vx) > 0.02 || Math.abs(nv.wz) > 0.02;
        window.nav2AutonomyActive = navWantsMove;
        const outBlocked = navWantsMove && Math.abs(ov.vx) < 0.01 && Math.abs(nv.vx) > 0.02;
        if (outBlocked && state.safetyStopped) {
            setBadge('nav2-gate-badge', 'GATED / CLAMPED BY SAFETY_STOP', '#ef4444');
        } else if (outBlocked) {
            setBadge('nav2-gate-badge', 'CONFLICT ON /cmd_vel (CHECK MANUAL/AUTO)', '#f59e0b');
        } else if (navWantsMove) {
            setBadge('nav2-gate-badge', 'AUTONOMOUS DRIVING', '#22c55e');
        } else {
            setBadge('nav2-gate-badge', 'IDLE (NO /cmd_vel_nav)', '#94a3b8');
        }
    }

    function appendLog(level, nodeName, text) {
        const box = $('nav2-log-console');
        if (!box) return;
        const warnOnly = $('nav2-log-warn-only') && $('nav2-log-warn-only').checked;
        // skip repetitive costmap resize/path-pass INFO noise when warnings-only is off
        if (level < 30 && (warnOnly || /Resizing |Passing new path/.test(text))) return;

        const lvlMap = { 10: ['DBG', '#64748b'], 20: ['INF', '#38bdf8'], 30: ['WRN', '#f59e0b'], 40: ['ERR', '#ef4444'], 50: ['FTL', '#ef4444'] };
        const [tag, col] = lvlMap[level] || ['LOG', '#cbd5e1'];
        const row = document.createElement('div');
        row.style.cssText = `color:${col}; border-bottom:1px solid rgba(255,255,255,0.04); padding:2px 0; word-break:break-word;`;
        const ts = new Date().toLocaleTimeString();
        row.textContent = `[${ts}] [${tag}] [${nodeName}] ${text}`;
        box.appendChild(row);
        while (box.children.length > 150) box.removeChild(box.firstChild);
        box.scrollTop = box.scrollHeight;
    }

    function drawCanvas() {
        const canvas = $('nav2-debug-canvas');
        if (!canvas) return;
        const ctx = canvas.getContext('2d');
        const W = canvas.width, H = canvas.height;
        ctx.fillStyle = '#050811';
        ctx.fillRect(0, 0, W, H);

        // view centered on rover, showing +-12 m window (24 m across)
        const viewM = 24.0;
        const pxPerM = Math.min(W, H) / viewM;
        const rx = state.odom ? state.odom.x : 0;
        const ry = state.odom ? state.odom.y : 0;
        const toPx = (wx, wy) => [W / 2 + (wx - rx) * pxPerM, H / 2 - (wy - ry) * pxPerM];

        // 1. draw /terrain/traversability cells
        if (state.grid) {
            const g = state.grid;
            const res = g.info.resolution, w = g.info.width, h = g.info.height;
            const ox = g.info.origin.position.x, oy = g.info.origin.position.y;
            const cellPx = Math.ceil(res * pxPerM) + 0.5;
            for (let gy = 0; gy < h; gy++) {
                const wy = oy + (gy + 0.5) * res;
                if (Math.abs(wy - ry) > viewM * 0.65) continue;
                for (let gx = 0; gx < w; gx++) {
                    const wx = ox + (gx + 0.5) * res;
                    if (Math.abs(wx - rx) > viewM * 0.65) continue;
                    const v = g.data[gy * w + gx];
                    if (v < 0 || v > 100) continue;
                    const [px, py] = toPx(wx, wy);
                    ctx.fillStyle = colorForCell(v);
                    ctx.fillRect(px - cellPx / 2, py - cellPx / 2, cellPx, cellPx);
                }
            }
        }

        // 2. draw 5 m reference rings around rover
        ctx.strokeStyle = 'rgba(148,163,184,0.18)';
        ctx.lineWidth = 1;
        for (const r of [5, 10]) {
            ctx.beginPath();
            ctx.arc(W / 2, H / 2, r * pxPerM, 0, Math.PI * 2);
            ctx.stroke();
        }

        // 3. draw active Nav2 /plan polyline + goal star
        if (state.plan.length > 0) {
            ctx.strokeStyle = '#22d3ee';
            ctx.lineWidth = 2.5;
            ctx.beginPath();
            state.plan.forEach((pt, idx) => {
                const [px, py] = toPx(pt.x, pt.y);
                if (idx === 0) ctx.moveTo(px, py); else ctx.lineTo(px, py);
            });
            ctx.stroke();
            const last = state.plan[state.plan.length - 1];
            const [gx, gy] = toPx(last.x, last.y);
            ctx.fillStyle = '#facc15';
            ctx.beginPath();
            ctx.arc(gx, gy, 5, 0, Math.PI * 2);
            ctx.fill();
        }

        // 4. draw rover footprint, heading arrow, and front/rear safety corridor boxes
        ctx.save();
        ctx.translate(W / 2, H / 2);
        ctx.rotate(-state.yaw);
        const drawBox = (xMin, xMax, halfY, stroke, fill) => {
            ctx.fillStyle = fill;
            ctx.strokeStyle = stroke;
            ctx.lineWidth = 1.5;
            const bx = xMin * pxPerM, by = -halfY * pxPerM;
            const bw = (xMax - xMin) * pxPerM, bh = 2 * halfY * pxPerM;
            ctx.fillRect(bx, by, bw, bh);
            ctx.strokeRect(bx, by, bw, bh);
        };
        drawBox(0.42, 1.10, 0.38, state.frontColor, state.frontColor + '33');
        drawBox(-1.10, -0.42, 0.38, state.rearColor, state.rearColor + '33');
        // rover chassis (0.70 x 0.60 m)
        drawBox(-0.35, 0.35, 0.30, '#f8fafc', 'rgba(56,189,248,0.45)');
        // forward nose triangle
        ctx.fillStyle = '#ffffff';
        ctx.beginPath();
        ctx.moveTo(0.42 * pxPerM, 0);
        ctx.lineTo(0.18 * pxPerM, -0.16 * pxPerM);
        ctx.lineTo(0.18 * pxPerM, 0.16 * pxPerM);
        ctx.closePath();
        ctx.fill();
        ctx.restore();

        // overlay coordinates + plan length
        ctx.fillStyle = '#cbd5e1';
        ctx.font = '11px monospace';
        ctx.fillText(`odom: (${rx.toFixed(2)}, ${ry.toFixed(2)}, z=${(state.odom ? state.odom.z : 0).toFixed(2)}m) | plan: ${state.plan.length} poses | +/-12m view`, 8, 16);
    }

    function addSub(ros, name, messageType, cb, extra) {
        const t = new ROSLIB.Topic(Object.assign({ ros, name, messageType }, extra || {}));
        t.subscribe(cb);
        subs.push(t);
    }

    function setResumeButton(enabled, pausedSource) {
        const resumeBtn = $('btn-mux-resume');
        if (!resumeBtn) return;
        resumeBtn.disabled = !enabled;
        resumeBtn.style.opacity = enabled ? '1' : '0.45';
        resumeBtn.style.cursor = enabled ? 'pointer' : 'not-allowed';
        resumeBtn.textContent = enabled && pausedSource ? `RESUME ${String(pausedSource).toUpperCase()}` : 'RESUME AUTO';
    }

    function updateMuxWatchdog() {
        if (lastMuxStatusMs > 0 && (Date.now() - lastMuxStatusMs) > 1500) {
            lastMuxStatusMs = 0;
            setBadge('mux-owner-badge', 'MUX: OFFLINE', '#94a3b8');
            setResumeButton(false, null);
        }
    }

    window.cleanupNav2Debug = function () {
        subs.forEach((s) => { try { s.unsubscribe(); } catch (_) {} });
        subs = [];
        muxResumePub = null;
        lastMuxStatusMs = 0;
        setBadge('mux-owner-badge', 'MUX: OFFLINE', '#94a3b8');
        setResumeButton(false, null);
    };

    window.initNav2Debug = function (ros) {
        window.cleanupNav2Debug();
        muxResumePub = new ROSLIB.Topic({ ros, name: '/cmd_vel_mux/resume', messageType: 'std_msgs/msg/Bool' });

        const clearBtn = $('btn-nav2-clear-log');
        if (clearBtn && !clearBtn._bound) {
            clearBtn._bound = true;
            clearBtn.addEventListener('click', () => {
                if ($('nav2-log-console')) $('nav2-log-console').innerHTML = '';
            });
        }
        const resumeBtn = $('btn-mux-resume');
        if (resumeBtn && !resumeBtn._bound) {
            resumeBtn._bound = true;
            resumeBtn.addEventListener('click', () => {
                if (muxResumePub && !resumeBtn.disabled) {
                    muxResumePub.publish(new ROSLIB.Message({ data: true }));
                }
            });
        }

        addSub(ros, '/cmd_vel/active_source', 'std_msgs/msg/String', (m) => {
            try {
                const muxStatus = JSON.parse(m.data);
                lastMuxStatusMs = Date.now();
                const active = String(muxStatus.active || 'idle').toUpperCase();
                const paused = muxStatus.paused ? String(muxStatus.paused).toUpperCase() : null;
                if (active === 'TELEOP') {
                    setBadge('mux-owner-badge', 'OWNER: TELEOP', '#38bdf8');
                } else if (active !== 'IDLE') {
                    setBadge('mux-owner-badge', `OWNER: ${active}`, '#22c55e');
                } else if (paused) {
                    setBadge('mux-owner-badge', `PAUSED: ${paused}`, '#f59e0b');
                } else {
                    setBadge('mux-owner-badge', 'OWNER: IDLE', '#94a3b8');
                }
                setResumeButton(Boolean(muxStatus.can_resume), paused);
            } catch (_) { /* ignore malformed mux status json */ }
        });

        addSub(ros, '/slam/health', 'std_msgs/msg/Bool', (m) => {
            state.slamHealthy = m.data;
            setBadge('nav2-slam-badge', m.data ? 'HEALTHY' : 'UNHEALTHY', m.data ? '#22c55e' : '#ef4444');
        });

        addSub(ros, '/safety/stop', 'std_msgs/msg/Bool', (m) => {
            state.safetyStopped = m.data;
            setBadge('nav2-safety-badge', m.data ? 'TRIPPED' : 'CLEAR', m.data ? '#ef4444' : '#22c55e');
        });

        addSub(ros, '/safety/corridors', 'visualization_msgs/msg/MarkerArray', (m) => {
            (m.markers || []).forEach((mk) => {
                const col = mk.color.r > 0.8 && mk.color.g < 0.3 ? '#ef4444' : (mk.color.r > 0.8 ? '#f59e0b' : '#22c55e');
                if (mk.id === 0) state.frontColor = col;
                if (mk.id === 1) state.rearColor = col;
            });
            drawCanvas();
        }, { throttle_rate: 200 });

        addSub(ros, '/odom/slam', 'nav_msgs/msg/Odometry', (m) => {
            const p = m.pose.pose.position;
            const a = quatToAngles(m.pose.pose.orientation);
            state.odom = p;
            state.roll = a.roll; state.pitch = a.pitch; state.yaw = a.yaw; state.tilt = a.tilt;
            const col = a.tilt >= 25 ? '#ef4444' : (a.tilt >= 18 ? '#f59e0b' : '#22c55e');
            setBadge('nav2-tilt-badge', `${a.tilt.toFixed(1)} deg`, col);
            if ($('nav2-tilt-detail')) {
                $('nav2-tilt-detail').textContent = `roll ${a.roll.toFixed(1)}° | pitch ${a.pitch.toFixed(1)}° | z ${p.z.toFixed(2)} m`;
            }
            if ($('nav2-tilt-bar')) {
                $('nav2-tilt-bar').style.width = `${Math.min(100, a.tilt / 28 * 100)}%`;
                $('nav2-tilt-bar').style.background = col;
            }
            drawCanvas();
        }, { throttle_rate: 150 });

        addSub(ros, '/cmd_vel_nav', 'geometry_msgs/msg/Twist', (m) => {
            state.navCmd = { vx: m.linear.x, wz: m.angular.z, t: Date.now() };
            updateVelocityUI();
        }, { throttle_rate: 100 });

        addSub(ros, '/cmd_vel', 'geometry_msgs/msg/Twist', (m) => {
            state.outCmd = { vx: m.linear.x, wz: m.angular.z, t: Date.now() };
            updateVelocityUI();
        }, { throttle_rate: 100 });

        addSub(ros, '/terrain/traversability', 'nav_msgs/msg/OccupancyGrid', (m) => {
            state.grid = m;
            drawCanvas();
        }, { throttle_rate: 500 });

        addSub(ros, '/plan', 'nav_msgs/msg/Path', (m) => {
            state.plan = (m.poses || []).map((ps) => ps.pose.position);
            drawCanvas();
        }, { throttle_rate: 300 });

        addSub(ros, '/navigate_to_pose/_action/status', 'action_msgs/msg/GoalStatusArray', (m) => {
            const list = m.status_list || [];
            if (!list.length) return;
            const st = list[list.length - 1].status;
            const [lbl, col] = GOAL_STATUS[st] || ['UNKNOWN', '#94a3b8'];
            setBadge('nav2-goal-badge', lbl, col);
        });

        addSub(ros, '/navigate_to_pose/_action/feedback', 'nav2_msgs/action/NavigateToPose_FeedbackMessage', (m) => {
            const fb = m.feedback || {};
            if ($('nav2-goal-detail')) {
                const d = (fb.distance_remaining !== undefined) ? `${fb.distance_remaining.toFixed(2)} m` : '--';
                const rec = fb.number_of_recoveries || 0;
                const sec = fb.navigation_time ? fb.navigation_time.sec : 0;
                $('nav2-goal-detail').textContent = `dist ${d} | recoveries ${rec} | elapsed ${sec}s`;
            }
        }, { throttle_rate: 250 });

        addSub(ros, '/rosout', 'rcl_interfaces/msg/Log', (m) => {
            const clean = (m.name || '').replace(/^\/+/, '').split('.')[0];
            if (NAV_NODES.has(clean)) appendLog(m.level, clean, m.msg || '');
        });

        drawCanvas();
    };

    setInterval(() => {
        updateVelocityUI();
        updateMuxWatchdog();
    }, 500);
})();
