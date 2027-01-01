let currentTab = 'overview';
let codesData = [];

// 透明挂载 X-Shiqian-Token 请求头（仅驻留当前浏览器会话内存 sessionStorage，绝不落盘）
const _SHIQIAN_TOKEN_STORAGE_KEY = 'shiqian_bridge_token';
let _lastAuthPromptAt = 0;
(function installShiqianAuthFetch() {
    const rawFetch = window.fetch.bind(window);
    window.fetch = function(input, init) {
        const urlStr = typeof input === 'string' ? input : ((input && input.url) || '');
        const isLocalApi = urlStr.startsWith('/api/') || urlStr.startsWith(window.location.origin + '/api/');
        let nextInit = init ? Object.assign({}, init) : {};
        if (isLocalApi) {
            const tok = (sessionStorage.getItem(_SHIQIAN_TOKEN_STORAGE_KEY) || '').trim();
            if (tok) {
                const hdrs = new Headers(nextInit.headers || {});
                if (!hdrs.has('X-Shiqian-Token')) {
                    hdrs.set('X-Shiqian-Token', tok);
                }
                nextInit.headers = hdrs;
            }
        }
        return rawFetch(input, nextInit).then(resp => {
            if (isLocalApi && (resp.status === 401 || resp.status === 403)) {
                resp.clone().json().then(j => {
                    if (j && j.auth_required && Date.now() - _lastAuthPromptAt > 4000) {
                        _lastAuthPromptAt = Date.now();
                        const drawer = document.getElementById('promise-drawer');
                        if (drawer && !drawer.classList.contains('open')) {
                            drawer.classList.add('open');
                        }
                        const inp = document.getElementById('prm-session-token');
                        if (inp) inp.focus();
                        showToast(j.msg || '需要验证 X-Shiqian-Token 跨端操控口令', 'error');
                    }
                }).catch(() => {});
            }
            return resp;
        });
    };
})();

function switchTab(tabId) {
    document.querySelectorAll('main > div > section').forEach(el => el.classList.add('hidden'));
    document.getElementById(`tab-${tabId}`).classList.remove('hidden');
    const mobSel = document.getElementById('prm-mobile-tab');
    if (mobSel && mobSel.value !== tabId) mobSel.value = tabId;
    
    document.querySelectorAll('nav button').forEach(btn => {
        btn.classList.remove('bg-indigo-50', 'text-indigo-600');
        btn.classList.add('text-slate-600');
    });
    const activeBtn = document.getElementById(`nav-${tabId}`);
    if (activeBtn) {
        activeBtn.classList.remove('text-slate-600');
        activeBtn.classList.add('bg-indigo-50', 'text-indigo-600');
    }
    currentTab = tabId;
    if (tabId === 'redeem') loadRedeemCodes();
    if (tabId === 'settings') loadConfigToForm();
    if (tabId === 'processes') fetchLogs();
    if (tabId === 'sensors') startSensorPolling(); else stopSensorPolling();
    if (tabId === 'motion') startMotionPolling(); else stopMotionPolling();
    if (tabId === 'control') startReceptionPolling(); else stopReceptionPolling();
    if (tabId === 'planner') startPlannerPolling(); else { stopPlannerPolling(); if (typeof _plKmStopNow === 'function' && _plKmActiveDir) _plKmStopNow('切换页面自动停步'); }
}

function showToast(message, type = 'success') {
    const container = document.getElementById('toast-container');
    const toast = document.createElement('div');
    const bgColor = type === 'success' ? 'bg-slate-900 text-white' : 'bg-rose-600 text-white';
    toast.className = `${bgColor} px-4 py-3 rounded-xl text-sm font-medium shadow-lg transition-all transform translate-y-2 opacity-0 flex items-center space-x-2`;
    toast.innerHTML = `<span>${message}</span>`;
    container.appendChild(toast);
    
    setTimeout(() => { toast.classList.remove('translate-y-2', 'opacity-0'); }, 10);
    setTimeout(() => {
        toast.classList.add('translate-y-2', 'opacity-0');
        setTimeout(() => toast.remove(), 300);
    }, 3000);
}

function checkHealth() {
    refreshLlmBadge();
    refreshPromiseStatus(false);
    fetch('/api/health')
        .then(res => res.json())
        .then(data => {
            if (data.ok) {
                const info = data.data;
                if (!info.dependencies_installed) {
                    document.getElementById('health-banner').classList.remove('hidden');
                } else {
                    document.getElementById('health-banner').classList.add('hidden');
                }
                if (info.auth) {
                    updateAuthAndNetworkBadges(info.auth);
                }
            }
        });

    fetch('/api/status')
        .then(res => res.json())
        .then(data => {
            if (data.ok) {
                const st = data.data;
                const anyAlive = Object.values(st.modules).some(m => m.alive);
                
                const dot = document.getElementById('global-status-dot');
                const txt = document.getElementById('global-status-text');
                if (anyAlive) {
                    dot.className = 'w-2.5 h-2.5 rounded-full bg-emerald-500 animate-pulse';
                    txt.innerText = '系统运行中';
                } else {
                    dot.className = 'w-2.5 h-2.5 rounded-full bg-slate-300';
                    txt.innerText = '系统已停止';
                }

                const sysDot = document.getElementById('card-sys-dot');
                const sysTxt = document.getElementById('card-sys-text');
                if (anyAlive) {
                    sysDot.className = 'w-3 h-3 rounded-full bg-emerald-500 animate-pulse';
                    sysTxt.innerText = '正常运行';
                    document.getElementById('btn-quick-start').innerText = '停止全部服务';
                    document.getElementById('btn-quick-start').onclick = stopSystem;
                } else {
                    sysDot.className = 'w-3 h-3 rounded-full bg-slate-300';
                    sysTxt.innerText = '未启动';
                    document.getElementById('btn-quick-start').innerText = '一键启动全部服务';
                    document.getElementById('btn-quick-start').onclick = startSystem;
                }

                const g1Dot = document.getElementById('card-g1-dot');
                const g1Txt = document.getElementById('card-g1-text');
                if (st.g1_connected) {
                    g1Dot.className = 'w-3 h-3 rounded-full bg-emerald-500';
                    g1Txt.innerText = '在线连通';
                } else {
                    g1Dot.className = 'w-3 h-3 rounded-full bg-slate-300';
                    g1Txt.innerText = '离线 / 未连通';
                }

                updateModuleBadge('asr', st.modules.asr);
                updateModuleBadge('redeem', st.modules.redeem);
                updateModuleBadge('mock', st.modules.mock);
                updateModuleBadge('sensor', st.modules.sensor);
                updateModuleBadge('motion', st.modules.motion);
                updateModuleBadge('vision', st.modules.vision);
                updateModuleBadge('nav5020', st.modules.nav5020);
                updateSayState(st.modules.asr);
                if (currentTab === 'processes') fetchLogs();
                if (st.sensor && currentTab !== 'sensors') {
                    // 概览页也能看到传感器桥的真实链路状态
                    const g1Txt = document.getElementById('card-g1-text');
                    if (g1Txt && st.sensor.ready) {
                        g1Txt.innerText = `在线连通 · ${st.sensor.hz} Hz`;
                    } else if (g1Txt && st.sensor.bridge) {
                        g1Txt.innerText = `桥已启动，机器人未就绪${st.sensor.not_ready_reason ? ' · ' + st.sensor.not_ready_reason : ''}`;
                    }
                }
                updateMascotFromStatus(st);
            }
        });
}

function refreshLlmBadge() {
    fetch('/api/llm/status').then(r => r.json()).then(d => {
        const dot = document.getElementById('mod-llm-dot');
        const txt = document.getElementById('mod-llm-txt');
        if (!dot || !txt) return;
        const ok = !!d.ok;
        dot.className = 'w-2.5 h-2.5 rounded-full ' + (ok ? 'bg-emerald-500' : 'bg-slate-300');
        txt.innerText = ok ? '就绪' : '未启动';
        txt.className = 'text-sm font-medium ' + (ok ? 'text-emerald-600' : 'text-slate-700');
    }).catch(() => { });
}

function updateSayState(mod) {
    const el = document.getElementById('say-state');
    if (!el) return;
    if (mod && mod.state === 'running') {
        el.innerText = mod.pid ? `运行中 · PID ${mod.pid}` : '运行中';
        el.className = 'text-xs text-emerald-600 font-medium shrink-0';
    } else if (mod && (mod.state === 'failed' || mod.state === 'missing')) {
        el.innerText = '语音主程序启动失败';
        el.className = 'text-xs text-rose-600 font-medium shrink-0';
    } else if (mod && mod.state === 'starting') {
        el.innerText = '正在启动…';
        el.className = 'text-xs text-amber-600 font-medium shrink-0';
    } else {
        el.innerText = '语音主程序未运行';
        el.className = 'text-xs text-slate-400 shrink-0';
    }
}

function updateModuleBadge(name, mod) {
    const alive = !!(mod && mod.alive);
    const state = (mod && mod.state) || 'stopped';
    const pid = mod && mod.pid;

    let label = '未运行';
    let textCls = 'text-slate-700';
    let dotCls = 'bg-slate-300';
    if (alive && mod && mod.ready === false) {
        const why = mod.not_ready_reason ? ` · ${mod.not_ready_reason}` : '';
        label = `桥已启动，机器人未就绪${why}`;
        textCls = 'text-amber-600';
        dotCls = 'bg-amber-400';
    } else if (alive) {
        label = '运行中'; textCls = 'text-emerald-600'; dotCls = 'bg-emerald-500 animate-pulse';
    } else if (state === 'failed') {
        label = '启动失败'; textCls = 'text-rose-600'; dotCls = 'bg-rose-500';
    } else if (state === 'starting') {
        label = '启动中'; textCls = 'text-amber-600'; dotCls = 'bg-amber-400 animate-pulse';
    } else if (state === 'stopping') {
        label = '停止中'; textCls = 'text-slate-500'; dotCls = 'bg-amber-400';
    } else if (state === 'missing') {
        label = '未找到脚本'; textCls = 'text-slate-500'; dotCls = 'bg-slate-300';
    }

    const dot = document.getElementById(`mod-${name}-dot`);
    const txt = document.getElementById(`mod-${name}-txt`);
    if (dot && txt) {
        dot.className = `w-2.5 h-2.5 rounded-full ${dotCls}`;
        txt.innerText = label;
        txt.className = `text-sm font-medium ${textCls}`;
    }
    const pDot = document.getElementById(`proc-${name}-dot`);
    const pPid = document.getElementById(`proc-${name}-pid`);
    if (pDot && pPid) {
        pDot.className = `w-2.5 h-2.5 rounded-full ${dotCls}`;
        if (alive) {
            pPid.innerText = `PID: ${pid}`;
        } else if (state === 'failed') {
            pPid.innerText = `已退出（退出码 ${mod.exit_code}）`;
        } else {
            pPid.innerText = 'PID: 未运行';
        }
    }
}

function installEnv() {
    showToast('正在安装依赖包，请稍候...', 'success');
    fetch('/api/install', { method: 'POST' })
        .then(res => res.json())
        .then(data => {
            if (data.ok) {
                showToast('依赖安装成功！');
                document.getElementById('health-banner').classList.add('hidden');
            } else {
                showToast(data.msg || '安装失败', 'error');
            }
        });
}

function startSystem() {
    fetch('/api/start', { method: 'POST' }).then(res => res.json()).then(data => {
        showToast(data.msg);
        checkHealth();
    });
}
function stopSystem() {
    if (!confirm('确定要停止所有后台模块吗？')) return;
    fetch('/api/stop', { method: 'POST' }).then(res => res.json()).then(data => {
        showToast(data.msg);
        checkHealth();
    });
}
function restartSystem() {
    fetch('/api/restart', { method: 'POST' }).then(res => res.json()).then(data => {
        showToast(data.msg);
        checkHealth();
    });
}
function toggleSystem() {
    const btn = document.getElementById('btn-quick-start');
    if (btn.innerText.includes('启动')) {
        startSystem();
    } else {
        stopSystem();
    }
}
function restartModule(name) {
    fetch(`/api/module/${name}/restart`, { method: 'POST' }).then(res => res.json()).then(data => {
        showToast(data.msg);
        checkHealth();
    });
}

function fetchLogs() {
    fetch('/api/logs').then(res => res.json()).then(data => {
        if (data.ok) {
            const container = document.getElementById('log-container');
            container.innerHTML = data.data.map(log => `<div>${log}</div>`).join('');
            container.scrollTop = container.scrollHeight;
        }
    });
}

function loadRedeemCodes() {
    fetch('/api/redeem/list').then(res => res.json()).then(data => {
        if (data.ok) {
            codesData = data.data.codes;
            document.getElementById('redeem-today-badge').innerText = `${data.data.today_count} 人次`;
            document.getElementById('card-redeem-count').innerText = data.data.today_count;
            renderCodesTable(codesData);
        }
    });
}
function renderCodesTable(list) {
    const tbody = document.getElementById('codes-table-body');
    tbody.innerHTML = list.map(item => `
        <tr class="hover:bg-slate-50/50">
            <td class="py-3 px-6 font-mono font-medium text-slate-800">${item.code}</td>
            <td class="py-3 px-6">
                <span class="px-2.5 py-1 rounded-full text-xs font-medium ${item.status === 'redeemed' ? 'bg-emerald-50 text-emerald-600' : 'bg-slate-100 text-slate-600'}">
                    ${item.status === 'redeemed' ? '已核销' : (item.status === 'void' ? '已作废' : '未使用')}
                </span>
            </td>
            <td class="py-3 px-6 text-slate-500 text-xs">${item.time || '-'}</td>
            <td class="py-3 px-6 text-right">
                <button onclick="voidCode('${item.code}')" class="text-xs text-rose-600 hover:text-rose-700 font-medium">作废</button>
            </td>
        </tr>
    `).join('');
}
function filterCodes() {
    const keyword = document.getElementById('redeem-search').value.toLowerCase();
    const filtered = codesData.filter(i => i.code.toLowerCase().includes(keyword));
    renderCodesTable(filtered);
}
function doRedeem() {
    const code = document.getElementById('redeem-input').value.trim();
    if (!code) {
        showToast('请输入兑换码', 'error');
        return;
    }
    fetch('/api/redeem', {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify({ code })
    }).then(res => res.json()).then(data => {
        if (data.ok) {
            showToast(data.msg, 'success');
            document.getElementById('redeem-input').value = '';
            loadRedeemCodes();
        } else {
            showToast(data.msg, 'error');
        }
    });
}
function voidCode(code) {
    if (!confirm(`确定要作废兑换码 ${code} 吗？`)) return;
    fetch('/api/redeem/void', {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify({ code })
    }).then(res => res.json()).then(data => {
        showToast(data.msg);
        loadRedeemCodes();
    });
}
function exportCSV() {
    window.location.href = '/api/redeem/export';
}

function toggleMockMode(checkbox) {
    if (checkbox.checked) {
        fetch('/api/demo/start', { method: 'POST' }).then(res => res.json()).then(data => {
            showToast(data.msg);
            checkHealth();
        });
    } else {
        fetch('/api/demo/stop', { method: 'POST' }).then(res => res.json()).then(data => {
            showToast(data.msg);
            checkHealth();
        });
    }
}
function loadConfigToForm() {
    fetch('/api/config').then(res => res.json()).then(data => {
        if (data.ok) {
            const cfg = data.data;
            const form = document.getElementById('settings-form');
            if (cfg.g1) {
                form.elements['g1_roboturl'].value = cfg.g1.roboturl || '';
                form.elements['g1_wsurl'].value = cfg.g1.wsurl || '';
            }
            if (cfg.server) {
                form.elements['server_consoleport'].value = cfg.server.consoleport || 5000;
                form.elements['server_redeemport'].value = cfg.server.redeemport || 5001;
            }
            if (cfg.llm) {
                form.elements['llm_apiurl'].value = cfg.llm.apiurl || '';
                form.elements['llm_model'].value = cfg.llm.model || '';
                form.elements['llm_apikey'].value = cfg.llm.apikey || '';
            }
            if (cfg.redeem) {
                form.elements['redeem_adminpassword'].value = cfg.redeem.adminpassword || '';
            }
            if (cfg.behavior) {
                form.elements['behavior_actioncooldownsec'].value = cfg.behavior.actioncooldownsec || 2;
                form.elements['behavior_requestttlsec'].value = cfg.behavior.requestttlsec || 60;
                form.elements['behavior_tts_volume'].value = cfg.behavior.tts_volume || 80;
            }
            if (form.elements['sensor_python']) {
                form.elements['sensor_python'].value = (cfg.sensor && cfg.sensor.python) || '';
            }
            if (cfg.avatar) {
                if (form.elements['avatar_enabled']) form.elements['avatar_enabled'].checked = cfg.avatar.enabled !== false;
                if (form.elements['avatar_boot_enabled']) form.elements['avatar_boot_enabled'].checked = cfg.avatar.boot_enabled !== false;
                if (form.elements['avatar_boot_duration_ms']) form.elements['avatar_boot_duration_ms'].value = cfg.avatar.boot_duration_ms || 4200;
            }
            const pb = cfg.promise_bridge || {};
            if (form.elements['promise_url']) form.elements['promise_url'].value = pb.url || 'http://127.0.0.1:7100';
            if (form.elements['promise_token_env']) form.elements['promise_token_env'].value = pb.token_env || 'SHIQIAN_BRIDGE_TOKEN';
            if (form.elements['promise_bind_host']) form.elements['promise_bind_host'].value = pb.bind_host || '127.0.0.1';
            if (form.elements['promise_auth_header']) form.elements['promise_auth_header'].value = pb.promise_auth_header || '';
            if (form.elements['promise_enabled']) form.elements['promise_enabled'].checked = pb.enabled !== false;
            if (form.elements['promise_allow_tailscale']) form.elements['promise_allow_tailscale'].checked = pb.allow_tailscale !== false;
        }
    });
}
function saveConfig(e) {
    e.preventDefault();
    const form = e.target;
    const newConfig = {
        g1: {
            roboturl: form.elements['g1_roboturl'].value,
            wsurl: form.elements['g1_wsurl'].value,
            apikey: form.elements['llm_apikey'].value,
            actionendpoint: "/triggeraction/{actionid}",
            actionstatusendpoint: "/actionstatus/{requestid}"
        },
        server: {
            consoleport: parseInt(form.elements['server_consoleport'].value) || 5000,
            redeemport: parseInt(form.elements['server_redeemport'].value) || 5001,
            mock_port: 8080
        },
        llm: {
            apiurl: form.elements['llm_apiurl'].value,
            apikey: form.elements['llm_apikey'].value,
            model: form.elements['llm_model'].value
        },
        redeem: {
            adminpassword: form.elements['redeem_adminpassword'].value,
            logenabled: true
        },
        behavior: {
            actioncooldownsec: parseInt(form.elements['behavior_actioncooldownsec'].value) || 2,
            requestttlsec: parseInt(form.elements['behavior_requestttlsec'].value) || 60,
            callbacktimeoutsec: 5,
            tts_volume: parseInt(form.elements['behavior_tts_volume'].value) || 80
        },
        sensor: {
            python: form.elements['sensor_python'] ? form.elements['sensor_python'].value.trim() : ''
        },
        avatar: {
            enabled: form.elements['avatar_enabled'] ? !!form.elements['avatar_enabled'].checked : true,
            boot_enabled: form.elements['avatar_boot_enabled'] ? !!form.elements['avatar_boot_enabled'].checked : true,
            boot_duration_ms: parseInt(form.elements['avatar_boot_duration_ms'] && form.elements['avatar_boot_duration_ms'].value) || 4200
        },
        promise_bridge: {
            enabled: form.elements['promise_enabled'] ? !!form.elements['promise_enabled'].checked : true,
            url: (form.elements['promise_url'] && form.elements['promise_url'].value.trim()) || 'http://127.0.0.1:7100',
            token_env: (form.elements['promise_token_env'] && form.elements['promise_token_env'].value.trim()) || 'SHIQIAN_BRIDGE_TOKEN',
            bind_host: (form.elements['promise_bind_host'] && form.elements['promise_bind_host'].value.trim()) || '127.0.0.1',
            promise_auth_header: (form.elements['promise_auth_header'] && form.elements['promise_auth_header'].value) || '',
            allow_tailscale: form.elements['promise_allow_tailscale'] ? !!form.elements['promise_allow_tailscale'].checked : true
        }
    };

    fetch('/api/config', {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify(newConfig)
    }).then(res => res.json()).then(data => {
        if (data.ok) {
            showToast('配置保存成功！端口或监听网卡改动需重启服务生效。');
            refreshPromiseStatus(true);
        } else {
            showToast(data.msg || '保存失败', 'error');
        }
    });
}
function rollbackConfig() {
    if (!confirm('确定要回滚到上一次保存的配置吗？')) return;
    fetch('/api/rollback_config', { method: 'POST' }).then(res => res.json()).then(data => {
        if (data.ok) {
            showToast(data.msg);
            loadConfigToForm();
        } else {
            showToast(data.msg, 'error');
        }
    });
}

function detectBridgePython() {
    const box = document.getElementById('sensor-python-detect-result');
    if (box) {
        box.classList.remove('hidden');
        box.innerText = '正在检测 Bridge Python 解释器...';
    }
    fetch('/api/sensors/info?force=1')
        .then(res => res.json())
        .then(res => {
            if (!res.ok || !res.data) {
                if (box) box.innerText = '检测失败：' + (res.msg || '未知错误');
                showToast(res.msg || '检测失败', 'error');
                return;
            }
            const d = res.data;
            const statusText = d.python_ok
                ? `可用：${d.python || ''}`
                : '未找到可用解释器';
            const cands = (d.candidates && d.candidates.length)
                ? d.candidates.map(c => '  - ' + c).join('\n')
                : '  （无）';
            if (box) {
                box.innerText = `${statusText}\n说明：${d.python_msg || ''}\n候选路径（${(d.candidates || []).length} 个）：\n${cands}`;
            }
            showToast(d.python_ok ? 'Bridge Python 检测通过' : 'Bridge Python 检测未通过', d.python_ok ? 'success' : 'error');
        })
        .catch(() => {
            if (box) box.innerText = '检测请求失败：主控台无响应';
            showToast('检测请求失败', 'error');
        });
}

/* ==================================================================
   机器人传感页
   ------------------------------------------------------------------
   页面只跟主控台说话（/api/sensors/*），主控台再转发到 127.0.0.1:5011
   的传感器桥。轮询间隔 600ms：关节 29 路 + IMU 足够流畅，又不会打满。
   ================================================================== */
let sensorTimer = null;
let sensorJointsBuilt = 0;
let videoStreaming = false;

function setPill(id, text, state) {
    const el = document.getElementById(id);
    if (!el) return;
    const dot = el.querySelector('.g1-dot');
    if (dot) dot.className = 'g1-dot' + (state === 'on' ? ' on' : state === 'warn' ? ' warn' : state === 'off' ? ' off' : '');
    const label = el.querySelector('span');
    if (label) label.innerText = text;
}

function startSensorPolling() {
    if (sensorTimer) return;
    pollSensors();
    sensorTimer = setInterval(pollSensors, 600);
}

function stopSensorPolling() {
    if (sensorTimer) {
        clearInterval(sensorTimer);
        sensorTimer = null;
    }
    // 离开传感器页时断开 MJPEG 长连接，避免隐藏的视频流占用浏览器连接数
    const img = document.getElementById('g1-video-img');
    if (img && videoStreaming) {
        img.removeAttribute('src');
        videoStreaming = false;
    }
}

function pollSensors() {
    if (currentTab !== 'sensors') return;
    fetch('/api/sensors/state')
        .then(res => res.json())
        .then(data => {
            if (!data.ok) return sensorDown(data.msg || '传感器桥未启动');
            renderSensors(data);
        })
        .catch(() => sensorDown('传感器桥未启动'));
}

function sensorDown(msg) {
    setPill('g1-link-pill', '桥未启动', 'off');
    setPill('g1-video-pill', '不可用', 'off');
    setPill('g1-mic-pill', '不可用', 'off');
    const note = document.getElementById('g1-video-note');
    if (note) note.innerText = msg + ' · 点右上角「启动传感器桥」';
    videoStreaming = false;
    const img = document.getElementById('g1-video-img');
    if (img) { img.style.display = 'none'; img.removeAttribute('src'); }
    const empty = document.getElementById('g1-video-empty');
    if (empty) empty.style.display = 'flex';
}

function renderSensors(d) {
    // ---- 链路 ----
    const dds = d.dds || {};
    const link = d.link || {};
    if (dds.ready && link.lowstate_age_ms !== null && link.lowstate_age_ms < 2000) {
        setPill('g1-link-pill', `就绪 · DDS ${link.lowstate_hz} Hz`, 'on');
    } else if (!dds.ready) {
        const why = dds.error ? `DDS 未绑定（${dds.error}）` : 'DDS 未绑定';
        setPill('g1-link-pill', `桥已启动，机器人未就绪 · ${why}`, 'warn');
    } else {
        setPill('g1-link-pill', '桥已启动，机器人未就绪 · 无 lowstate', 'warn');
    }

    // ---- 视频 ----
    const v = d.video || {};
    const img = document.getElementById('g1-video-img');
    const empty = document.getElementById('g1-video-empty');
    const note = document.getElementById('g1-video-note');
    document.getElementById('g1-video-source').innerText = v.source === 'dds' ? 'rt/frontvideostream' : (v.source === 'url' ? '外部源' : '未配置');
    document.getElementById('g1-video-hz').innerText = v.hz ? `${v.hz} fps` : '—';
    document.getElementById('g1-video-codec').innerText = v.codec || '—';
    if (v.has_frame) {
        setPill('g1-video-pill', `${v.hz || 0} fps`, 'on');
        if (empty) empty.style.display = 'none';
        if (img) {
            img.style.display = 'block';
            if (!videoStreaming) {
                videoStreaming = true;
                img.src = '/api/sensors/video.mjpg?ts=' + Date.now();
            }
        }
    } else {
        setPill('g1-video-pill', v.source === 'none' ? '未订阅' : '无画面', 'warn');
        if (empty) empty.style.display = 'flex';
        if (note) {
            let msg = v.note || '';
            if (msg.indexOf('Timeout') >= 0) {
                msg = '视频源超时：相机可能掉线或没枚举到（检查头部相机排线/供电）。桥每 2 秒自动重连，插稳后画面会自己回来。';
            } else if (!msg) {
                msg = '机载相机没有出图：检查头部相机排线/供电，或 rt/frontvideostream 是否有发布者';
            }
            note.innerText = msg;
        }
        if (img) { img.style.display = 'none'; img.removeAttribute('src'); }
        videoStreaming = false;
    }

    // ---- 麦克风 ----
    const m = d.mic || {};
    const active = !!m.active;
    setPill('g1-mic-pill', active ? (m.age_ms !== null && m.age_ms < 1500 ? '采集中' : '等待音频') : '未采集', active ? 'on' : '');
    const bar = document.getElementById('g1-mic-bar');
    const pct = Math.min(100, Math.round((m.rms || 0) * 420));
    if (bar) bar.style.width = pct + '%';
    const db = m.rms > 0 ? (20 * Math.log10(m.rms)).toFixed(1) + ' dB' : '-∞ dB';
    document.getElementById('g1-mic-db').innerText = db;
    document.getElementById('g1-mic-packets').innerText = m.packets || 0;
    let asr = '—';
    const last = (d.audio || []).slice(-1)[0] || '';
    if (last.indexOf('play_state') >= 0) {
        asr = last.indexOf('"play_state":1') >= 0 ? '播报中' : '空闲';
    } else if (last.trim().startsWith('{')) {
        try {
            const j = JSON.parse(last);
            asr = j.text || j.asr || j.result || ('语音服务 ' + Object.keys(j).slice(0, 3).join('/'));
        } catch (e) {
            asr = '语音服务有数据';
        }
    } else if (last) {
        asr = last.length > 18 ? last.slice(0, 18) + '…' : last;
    }
    document.getElementById('g1-mic-asr').innerText = m.error ? ('错误：' + m.error) : asr;
    drawWave(m.envelope || []);

    // 录音是"最近一次"，停了也还在，标清楚免得误会在实时录
    document.getElementById('g1-mic-secs').innerText =
        (m.record_seconds || 0).toFixed(1) + ' s' + (active ? '' : '（上次）');

    // ---- 自动切句片段 ----
    const segs = d.segments || [];
    const list = document.getElementById('g1-segments');
    const pill = document.getElementById('g1-seg-pill');
    if (pill) {
        const label = pill.querySelector('span');
        if (label) label.innerText = `${(d.mic && d.mic.segments) || segs.length} 条`;
        pill.querySelector('.g1-dot').className = 'g1-dot' + (segs.length ? ' on' : '');
    }
    if (list) {
        const sig = segs.map(s => s.id).join(',');
        if (list.dataset.sig !== sig) {
            list.dataset.sig = sig;
            if (!segs.length) {
                list.innerHTML = '<div class="g1-sub">还没有片段。点左侧「开始自动监听」，然后正常说话即可。</div>';
            } else {
                list.innerHTML = segs.slice().reverse().map(s => `
                    <div class="g1-seg">
                        <span class="t">${s.time}</span>
                        <span class="d">${Number(s.dur).toFixed(2)}s</span>
                        <button onclick="playSeg('${s.id}')">播放</button>
                        <a href="/api/sensors/segments/${s.id}.wav" download>下载</a>
                    </div>`).join('');
            }
        }
    }

    // ---- IMU ----
    const imu = d.imu;
    if (imu) {
        const r = (imu.rpy[0] * 180 / Math.PI), p = (imu.rpy[1] * 180 / Math.PI), y = (imu.rpy[2] * 180 / Math.PI);
        document.getElementById('g1-rpy-r').innerText = r.toFixed(1) + '°';
        document.getElementById('g1-rpy-p').innerText = p.toFixed(1) + '°';
        document.getElementById('g1-rpy-y').innerText = y.toFixed(1) + '°';
        document.getElementById('g1-gyro').innerText = imu.gyro.map(x => x.toFixed(2)).join(', ');
        document.getElementById('g1-acc').innerText = imu.acc.map(x => x.toFixed(1)).join(', ');
        document.getElementById('g1-imu-temp').innerText = imu.temp + ' °C';
        const h = document.getElementById('g1-att-h');
        if (h) h.style.transform = `rotate(${r.toFixed(1)}deg) translateY(${Math.max(-40, Math.min(40, p * 1.1)).toFixed(1)}px)`;
        setPill('g1-imu-pill', '实时', 'on');
    } else {
        setPill('g1-imu-pill', '无数据', 'off');
    }

    // ---- 关节 ----
    const motors = d.motors || [];
    if (motors.length) {
        setPill('g1-joint-pill', `${motors.length} 路`, 'on');
        renderJoints(motors);
    } else {
        setPill('g1-joint-pill', '无数据', 'off');
    }

    // ---- 传感器清单 ----
    const chips = document.getElementById('g1-sensor-chips');
    if (chips && d.sensors) {
        chips.innerHTML = d.sensors.map(s => `
            <div class="g1-chip">
                <i class="g1-dot ${s.ok ? 'on' : ''}" style="margin-top:2px"></i>
                <div><div>${s.name}</div><small>${s.detail}</small></div>
            </div>`).join('');
    }
    const remote = document.getElementById('g1-remote');
    if (remote) remote.innerText = '遥控器 ' + (d.remote_hex || '—');
}

function renderJoints(motors) {
    const body = document.getElementById('g1-joint-body');
    if (!body) return;
    if (sensorJointsBuilt !== motors.length) {
        body.innerHTML = motors.map(m =>
            `<tr><td>${m.i}</td><td class="q"></td><td class="dq"></td><td class="tau"></td><td class="t"></td></tr>`
        ).join('');
        sensorJointsBuilt = motors.length;
    }
    const rows = body.children;
    for (let i = 0; i < motors.length && i < rows.length; i++) {
        const m = motors[i], tr = rows[i];
        tr.children[1].innerText = m.q.toFixed(3);
        tr.children[2].innerText = m.dq.toFixed(2);
        tr.children[3].innerText = m.tau.toFixed(1);
        tr.children[4].innerText = m.t;
    }
}

function drawWave(env) {
    const cv = document.getElementById('g1-mic-wave');
    if (!cv || !cv.getContext) return;
    const ctx = cv.getContext('2d');
    const w = cv.width, h = cv.height;
    ctx.clearRect(0, 0, w, h);
    ctx.fillStyle = '#f8fafc';
    ctx.fillRect(0, 0, w, h);
    const n = env.length;
    if (!n) {
        ctx.strokeStyle = '#e2e8f0';
        ctx.beginPath(); ctx.moveTo(0, h / 2); ctx.lineTo(w, h / 2); ctx.stroke();
        return;
    }
    const step = w / Math.max(60, n);
    for (let i = 0; i < n; i++) {
        const v = Math.min(1, env[i] * 6);
        const bh = Math.max(1.5, v * (h - 8));
        ctx.fillStyle = v > 0.75 ? '#f59e0b' : '#10b981';
        ctx.fillRect(i * step + 1, (h - bh) / 2, Math.max(2, step - 2), bh);
    }
}

function micStart() {
    fetch('/api/sensors/mic/start', {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify({ auto: true })
    })
        .then(r => r.json())
        .then(d => { showToast(d.msg || '已发送'); setTimeout(pollSensors, 800); })
        .catch(() => showToast('麦克风启动失败', 'error'));
}

function micStop() {
    fetch('/api/sensors/mic/stop', { method: 'POST' })
        .then(r => r.json())
        .then(d => { showToast(d.msg || '已发送'); pollSensors(); })
        .catch(() => showToast('停止失败', 'error'));
}

function downloadWav() {
    window.location.href = '/api/sensors/mic.wav';
}

function playSeg(id) {
    const a = document.getElementById('g1-audio');
    if (!a) return;
    a.src = `/api/sensors/segments/${id}.wav?ts=${Date.now()}`;
    a.play().catch(() => showToast('播放失败', 'error'));
}

function clearSegments() {
    if (!confirm('清空已切出来的片段（文件也会删掉）？')) return;
    fetch('/api/sensors/segments/clear', { method: 'POST' })
        .then(r => r.json())
        .then(d => { showToast(d.msg || '已清空'); pollSensors(); })
        .catch(() => showToast('清空失败', 'error'));
}

function robotSay(text) {
    const box = document.getElementById('g1-tts-text');
    const content = (text || (box && box.value) || '').trim();
    if (!content) {
        showToast('先说点什么', 'error');
        return;
    }
    fetch('/api/sensors/tts', {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify({ text: content })
    })
        .then(r => r.json())
        .then(d => showToast(d.msg || (d.ok ? '已播报' : '播报失败'), d.ok ? 'success' : 'error'))
        .catch(() => showToast('播报请求失败', 'error'));
}

function startSensorBridge() {
    showToast('正在拉起传感器桥…');
    fetch('/api/sensors/start', { method: 'POST' })
        .then(r => r.json())
        .then(d => {
            showToast(d.msg || (d.ok ? '已启动' : '启动失败'));
            setTimeout(() => { startSensorPolling(); checkHealth(); }, 2200);
        })
        .catch(() => showToast('启动失败：主控台无响应', 'error'));
}

window.onload = function() {
    checkHealth();
    loadRedeemCodes();
    setInterval(checkHealth, 4000);
    // 支持 #sensors 这种直达链接（截图/排障时好用）
    rcFillPoses(null);
    const hash = (location.hash || '').replace('#', '');
    if (hash && document.getElementById('tab-' + hash)) switchTab(hash);
};

/* ==================================================================
   动作模组页
   ------------------------------------------------------------------
   页面只跟主控台说话（/api/motion/*），主控台再转发到 127.0.0.1:5012
   的动作桥。动作桥用 conda g1 解释器跑，负责真正的 DDS 回放。
   ================================================================== */
let motionTimer = null;
let motionSelected = null;
let motionLibrary = [];

function startMotionPolling() {
    if (motionTimer) return;
    pollMotion();
    motionTimer = setInterval(pollMotion, 800);
}

function stopMotionPolling() {
    if (motionTimer) { clearInterval(motionTimer); motionTimer = null; }
}

function startMotionBridge() {
    showToast('正在拉起动作模组桥…');
    fetch('/api/motion/start', { method: 'POST' })
        .then(r => r.json())
        .then(d => {
            showToast(d.msg || (d.ok ? '已启动' : '启动失败'), d.ok ? 'success' : 'error');
            setTimeout(() => startMotionPolling(), 2200);
        })
        .catch(() => showToast('启动失败：主控台无响应', 'error'));
}

function pollMotion() {
    if (currentTab !== 'motion') return;
    fetch('/api/motion/state')
        .then(r => r.json())
        .then(d => {
            if (!d.ok) return motionDown(d.msg || '动作桥未启动');
            renderMotionState(d);
        })
        .catch(() => motionDown('动作桥未启动'));
}

function motionDown(msg) {
    setPill('motion-link-pill', '桥未启动', 'off');
    setPill('motion-state-pill', '不可用', 'off');
    const sel = document.getElementById('motion-selected');
    if (sel) sel.innerText = msg + ' · 点右上角「启动动作桥」';
}

function renderMotionState(d) {
    if (d.ready) {
        const modeTxt = d.mode ? ` · 模式 ${d.mode}` : '';
        setPill('motion-link-pill', `就绪 · DDS 已连接${modeTxt}`, 'on');
    } else {
        let reason = '无 lowstate';
        if (!(d.dds && d.dds.ok)) reason = 'DDS 未绑定';
        else if (!d.reachable) reason = 'ping 失败';
        setPill('motion-link-pill', `桥已启动，机器人未就绪 · ${reason}`, 'warn');
    }
    // 机器人链路
    if (!d.reachable) {
        setPill('motion-state-pill', '机器人不可达', 'warn');
    }
    // 动作库
    motionLibrary = d.library || [];
    document.getElementById('motion-count').innerText = motionLibrary.length + ' 个';
    renderMotionList();
    // 首次进页面自动选中第一个动作，曲线不至于空着
    if (!motionSelected && motionLibrary.length) {
        motionSelect(motionLibrary[0].name);
    }
    // 会话状态
    const s = d.session;
    const pct = s && s.frames ? Math.round((s.progress || 0) * 100) : 0;
    const bar = document.getElementById('motion-bar');
    if (bar) bar.style.width = pct + '%';
    const pctEl = document.getElementById('motion-progress-pct');
    if (pctEl) pctEl.innerText = pct + '%';
    const txt = document.getElementById('motion-progress-text');
    if (txt) {
        if (!s) txt.innerText = '—';
        else txt.innerText = (s.msg || s.state) + (s.frames ? ` · ${s.index}/${s.frames} 帧` : '');
    }
    if (s) {
        const map = { pending: ['排队中', 'warn'], releasing: ['释放模式中', 'warn'],
                      running: ['回放中', 'on'], done: ['已完成', 'on'],
                      stopped: ['已停止', 'off'], error: ['出错', 'off'] };
        const [label, st] = map[s.state] || [s.state, 'off'];
        setPill('motion-state-pill', label, st);
        if (s.state === 'error' && s.error) showToast(s.error, 'error');
    } else if (d.reachable) {
        setPill('motion-state-pill', '空闲', 'off');
    }
    const btn = document.getElementById('motion-play-btn');
    if (btn) btn.disabled = !!(s && ['pending', 'releasing', 'running'].includes(s.state));
}

function renderMotionList() {
    const box = document.getElementById('motion-list');
    if (!box) return;
    if (!motionLibrary.length) {
        box.innerHTML = '<div class="g1-sub">还没有动作，先导入一个 .g1motion 文件</div>';
        return;
    }
    box.innerHTML = motionLibrary.map(m => {
        const active = motionSelected === m.name ? ' active' : '';
        const dur = m.duration != null ? m.duration + 's' : '—';
        const frames = m.frames != null ? m.frames + ' 帧' : '—';
        const fps = m.fps != null ? m.fps + 'Hz' : '—';
        return `<div class="motion-row${active}" onclick="motionSelect('${m.name}')">
            <span class="nm">${m.name}</span>
            <span class="meta">${frames} · ${fps} · ${dur} · ${m.size_kb}KB</span>
            <span class="act">
                <button onclick="event.stopPropagation();motionSelect('${m.name}')">曲线</button>
                <button onclick="event.stopPropagation();motionSelect('${m.name}');motionPlay()">播放</button>
                <button class="del" onclick="event.stopPropagation();motionDelete('${m.name}')">删除</button>
            </span>
        </div>`;
    }).join('');
}

function motionSelect(name) {
    motionSelected = name;
    document.getElementById('motion-selected').innerText = '已选：' + name;
    renderMotionList();
    fetch('/api/motion/curve?name=' + encodeURIComponent(name))
        .then(r => r.json())
        .then(d => {
            if (!d.ok) return showToast(d.msg || '取曲线失败', 'error');
            drawMotionCurve(d);
        })
        .catch(() => showToast('取曲线失败', 'error'));
}

function drawMotionCurve(d) {
    const cv = document.getElementById('motion-curve');
    if (!cv) return;
    const ctx = cv.getContext('2d');
    const W = cv.width, H = cv.height;
    ctx.clearRect(0, 0, W, H);
    ctx.fillStyle = '#fff'; ctx.fillRect(0, 0, W, H);
    const labels = Object.keys(d.curves || {});
    if (!labels.length) return;
    let min = Infinity, max = -Infinity;
    labels.forEach(k => d.curves[k].forEach(v => { if (v < min) min = v; if (v > max) max = v; }));
    if (!isFinite(min) || max - min < 1e-6) { min -= 1; max += 1; }
    const padX = 30, padTop = 46, padBottom = 20;
    const y = v => H - padBottom - (v - min) / (max - min) * (H - padTop - padBottom);
    // 零线
    ctx.strokeStyle = '#eef2f7'; ctx.lineWidth = 1;
    ctx.beginPath(); ctx.moveTo(padX, y(0)); ctx.lineTo(W - padX, y(0)); ctx.stroke();
    const colors = ['#4f46e5', '#0ea5e9', '#f97316', '#ef4444', '#10b981'];
    labels.forEach((k, i) => {
        const arr = d.curves[k];
        ctx.strokeStyle = colors[i % colors.length];
        ctx.lineWidth = 1.6;
        ctx.beginPath();
        arr.forEach((v, j) => {
            const x = padX + j / Math.max(1, arr.length - 1) * (W - padX * 2);
            if (j === 0) ctx.moveTo(x, y(v)); else ctx.lineTo(x, y(v));
        });
        ctx.stroke();
        ctx.fillStyle = colors[i % colors.length];
        ctx.font = '11px sans-serif';
        ctx.fillText(k, padX + i * 78, 22);
    });
    document.getElementById('motion-curve-info').innerText =
        `${d.frames} 帧 · ${d.fps}Hz · 抽稀 1/${d.step}`;
}

function motionPickFile(input) {
    const f = input.files && input.files[0];
    if (f) motionUpload(f);
    input.value = '';
}

function motionUpload(file) {
    const okExt = /\.(g1motion|npy|csv)$/i.test(file.name);
    if (!okExt) return showToast('只支持 .g1motion / .npy / .csv', 'error');
    showToast('正在导入 ' + file.name + ' …');
    fetch('/api/motion/upload?name=' + encodeURIComponent(file.name), {
        method: 'POST',
        headers: { 'Content-Type': 'application/octet-stream' },
        body: file
    })
        .then(r => r.json())
        .then(d => {
            showToast(d.msg || (d.ok ? '已导入' : '导入失败'), d.ok ? 'success' : 'error');
            if (d.ok) { motionSelected = d.name; pollMotion(); setTimeout(() => motionSelect(d.name), 400); }
        })
        .catch(() => showToast('上传失败：主控台无响应', 'error'));
}

function motionPlay() {
    if (!motionSelected) return showToast('先在动作库里选一个动作', 'error');
    const speed = parseFloat(document.getElementById('motion-speed').value || '0.5');
    const mode = document.getElementById('motion-mode').value;
    const tip = mode === 'lowlevel'
        ? '低层模式会接管 29 个关节，没有吊架机器人会摔。确定继续？'
        : mode === 'policy'
            ? '策略模式：机器人会自己保持平衡，但这是首次真机验证前的实验模式。\n务必吊架 + 有人扶。确定继续？'
            : `将以 ${speed}x 回放 ${motionSelected}（上半身，内部平衡保持）。确定？`;
    if (!confirm(tip)) return;
    fetch('/api/motion/play', {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify({ name: motionSelected, speed: speed, mode: mode })
    })
        .then(r => r.json())
        .then(d => showToast(d.msg || (d.ok ? '已开始回放' : '回放失败'), d.ok ? 'success' : 'error'))
        .catch(() => showToast('回放请求失败', 'error'));
}

function motionStop() {
    fetch('/api/motion/stop', { method: 'POST' })
        .then(r => r.json())
        .then(d => { showToast(d.msg || (d.ok ? '已停止' : '当前没有播放'), d.ok ? 'success' : 'error'); pollMotion(); })
        .catch(() => showToast('停止请求失败', 'error'));
}

function motionDelete(name) {
    if (!confirm('删除动作模组 ' + name + ' ？')) return;
    fetch('/api/motion/delete', {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify({ name: name })
    })
        .then(r => r.json())
        .then(d => {
            showToast(d.msg || (d.ok ? '已删除' : '删除失败'), d.ok ? 'success' : 'error');
            if (d.ok) { if (motionSelected === name) motionSelected = null; pollMotion(); }
        })
        .catch(() => showToast('删除请求失败', 'error'));
}

// 拖拽导入
window.addEventListener('DOMContentLoaded', () => {
    const drop = document.getElementById('motion-drop');
    if (!drop) return;
    ['dragenter', 'dragover'].forEach(ev => drop.addEventListener(ev, e => {
        e.preventDefault(); e.stopPropagation(); drop.classList.add('over');
    }));
    ['dragleave', 'drop'].forEach(ev => drop.addEventListener(ev, e => {
        e.preventDefault(); e.stopPropagation(); drop.classList.remove('over');
    }));
    drop.addEventListener('drop', e => {
        const f = e.dataTransfer && e.dataTransfer.files && e.dataTransfer.files[0];
        if (f) motionUpload(f);
    });
});

/* ==================================================================
   接待工作台：听 → 生成 → 呈现/出票
   ------------------------------------------------------------------
   生成走随包千逐模型（qianzhu-9b:latest，由包内 Ollama 运行），由主控台转发；出票记录进 data/tickets.csv，
   礼品码从 codes.csv 的 unused 池里取，核销中心可直接核销。
   ================================================================== */
let rcTicket = null;
let rcLlmTimer = null;
let rcBusy = false;
let rcMicTimer = null;
let rcAutoTimer = null;
let rcLastAutoId = null;
let rcVisTimer = null;
let rcVisStreaming = false;

const RC_PATTERN_GLYPH = { star: '✦', heart: '♥', wave: '〜', emblem: '◈', spark: '✧', circle: '◯' };

function startReceptionPolling() {
    refreshLlm();
    loadReceptionToday();
    pollReceptionMic();
    rcPollAuto();
    rcLoadPoses();
    rcPollVision();
    if (!rcMicTimer) rcMicTimer = setInterval(pollReceptionMic, 1200);
    if (!rcAutoTimer) rcAutoTimer = setInterval(rcPollAuto, 1500);
    if (!rcVisTimer) rcVisTimer = setInterval(rcPollVision, 1500);
    if (rcLlmTimer) clearInterval(rcLlmTimer);
    rcLlmTimer = setInterval(() => { refreshLlm(true); }, 15000);
}

/* 姿势下拉直接用动作库；进页面时拉一次（不用先去「动作控制」） */
function rcLoadPoses() {
    fetch('/api/motion/state')
        .then(r => r.json())
        .then(d => {
            if (d && Array.isArray(d.library)) {
                motionLibrary = d.library;
                const sel = document.getElementById('rc-pose');
                rcFillPoses(sel ? sel.value : null);
            }
        })
        .catch(() => { });
}

function stopReceptionPolling() {
    const vimg = document.getElementById('rc-vis-img');
    if (vimg && rcVisStreaming) {
        vimg.removeAttribute('src');
        rcVisStreaming = false;
    }
    if (rcLlmTimer) { clearInterval(rcLlmTimer); rcLlmTimer = null; }
    if (rcMicTimer) { clearInterval(rcMicTimer); rcMicTimer = null; }
    if (rcAutoTimer) { clearInterval(rcAutoTimer); rcAutoTimer = null; }
    if (rcVisTimer) { clearInterval(rcVisTimer); rcVisTimer = null; }
}

/* ---- 自动接待：开一次，后面收音→识别→生成→播报→摆姿势全自动 ---- */
function rcToggleAuto(on) {
    fetch('/api/reception/auto', {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify({ on: !!on })
    }).then(r => r.json()).then(d => {
        if (!d.ok) {
            showToast(d.msg || '切换失败', 'error');
            const cb = document.getElementById('rc-auto-toggle');
            if (cb) cb.checked = !on;
            return;
        }
        showToast(d.msg);
        rcPollAuto();
    }).catch(() => {
        showToast('切换失败：主控台无响应', 'error');
        const cb = document.getElementById('rc-auto-toggle');
        if (cb) cb.checked = !on;
    });
}

function rcPollVision() {
    fetch('/api/vision/state')
        .then(r => r.json())
        .then(d => {
            const v = (d && d.data) || {};
            const img = document.getElementById('rc-vis-img');
            const empty = document.getElementById('rc-vis-empty');
            const pill = document.getElementById('rc-vis-pill');
            const setText = (id, t) => { const el = document.getElementById(id); if (el) el.innerText = t; };
            const ok = !!v.bridge;
            if (pill) {
                const dot = pill.querySelector('.g1-dot');
                if (dot) dot.className = 'g1-dot' + (v.present ? ' on' : (ok ? ' warn' : ' off'));
                const label = pill.querySelector('span');
                if (label) label.innerText = !ok ? '未启动' : (v.present ? '有人在场' : '无人');
            }
            const frameAge = v.last_frame_age_ms;
            const hasFrame = ok && frameAge !== null && frameAge !== undefined && frameAge < 4000;
            if (empty) {
                empty.innerText = !ok ? '视觉桥未启动'
                    : (hasFrame ? '' : (v.error || '相机没有画面（检查头部相机排线/供电）'));
            }
            if (img) {
                if (hasFrame) {
                    img.style.display = 'block';
                    if (empty) empty.style.display = 'none';
                    if (!rcVisStreaming) {
                        rcVisStreaming = true;
                        img.src = '/api/vision/stream.mjpg?ts=' + Date.now();
                    }
                } else {
                    img.style.display = 'none';
                    img.removeAttribute('src');
                    rcVisStreaming = false;
                    if (empty) empty.style.display = 'flex';
                }
            }
            setText('rc-vis-present', ok ? (v.present ? `在场 ${v.present_for || 0}s` : '无人') : '—');
            setText('rc-vis-count', ok ? `${(v.faces || []).length} / ${(v.persons || []).length}` : '—');
            const lidar = v.lidar || {};
            setText('rc-vis-lidar', lidar.online ? '在线（驱动未接入）' : '未上线');
            const cb = document.getElementById('rc-vis-auto');
            if (cb && cb.checked !== !!v.autostart) cb.checked = !!v.autostart;
        })
        .catch(() => { });
}

function rcVisionCfg() {
    const cb = document.getElementById('rc-vis-auto');
    fetch('/api/vision/config', {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify({ autostart: !!(cb && cb.checked) })
    }).then(r => r.json()).then(d => showToast(d.msg || '已保存'))
        .catch(() => showToast('保存失败', 'error'));
}

function rcPollAuto() {
    fetch('/api/reception/auto')
        .then(r => r.json())
        .then(d => {
            if (!d.ok) return;
            const a = d.data || {};
            const banner = document.getElementById('rc-auto-banner');
            if (banner) banner.classList.toggle('hidden', !a.on);
            const cb = document.getElementById('rc-auto-toggle');
            if (cb && cb.checked !== !!a.on) cb.checked = !!a.on;
            const note = document.getElementById('rc-auto-note');
            if (note) {
                let msg = a.note || (a.on ? '等待观众说话…' : '');
                if (a.on && a.asr_ready === false) {
                    msg += ' · 离线识别未就绪（' + (a.asr_error || 'vosk 未安装') + '）';
                }
                note.innerText = msg;
            }
            const cnt = document.getElementById('rc-auto-count');
            if (cnt) cnt.innerText = `${a.count || 0} 件`;
            if (a.last && a.last.ticket && a.last.ticket.id !== rcLastAutoId) {
                rcLastAutoId = a.last.ticket.id;
                rcTicket = a.last.ticket;
                rcRenderTicket({ ticket: a.last.ticket, reply: a.last.reply });
                const txt = document.getElementById('rc-text');
                if (txt && a.last.text) txt.value = a.last.text;
                const pill = document.getElementById('rc-gen-pill');
                if (pill) {
                    pill.querySelector('.g1-dot').className = 'g1-dot on';
                    pill.querySelector('span').innerText = '已生成（自动）';
                }
                loadReceptionToday();
                showToast(`自动完成 ${a.last.ticket.id}`);
            }
        })
        .catch(() => { });
}

function stopLlm() {
    if (!confirm('关闭本机千逐模型服务（Ollama）？下次要用再点「启动模型」。')) return;
    fetch('/api/llm/stop', { method: 'POST' })
        .then(r => r.json())
        .then(d => { showToast(d.msg || (d.ok ? '已关闭' : '关闭失败'), d.ok ? 'success' : 'error'); refreshLlm(true); })
        .catch(() => showToast('关闭失败：主控台无响应', 'error'));
}

function pollReceptionMic() {
    if (currentTab !== 'control') return;
    fetch('/api/sensors/state')
        .then(r => r.json())
        .then(d => {
            if (!d.ok) { setPill('rc-mic-pill', '传感桥未启动', 'off'); return; }
            const mic = d.mic || {};
            const rms = Number(mic.rms || 0);
            const db = rms > 1e-6 ? 20 * Math.log10(rms) : -90;
            const bar = document.getElementById('rc-mic-bar');
            const dbEl = document.getElementById('rc-mic-db');
            const on = !!(mic.active || mic.recording);
            if (bar) bar.style.width = on ? Math.max(2, Math.min(100, (db + 60) / 60 * 100)) + '%' : '0%';
            if (dbEl) dbEl.innerText = on ? `${db.toFixed(1)} dB` : '-∞ dB';
            setPill('rc-mic-pill', on ? `监听中 · ${mic.segments || 0} 句` : '未监听', on ? 'on' : 'off');
        })
        .catch(() => setPill('rc-mic-pill', '传感桥未启动', 'off'));
}

function startLlm() {
    showToast('正在拉起本机模型…');
    fetch('/api/llm/start', { method: 'POST' })
        .then(r => r.json())
        .then(d => { showToast(d.msg || (d.ok ? '已启动' : '启动失败'), d.ok ? 'success' : 'error'); refreshLlm(true); })
        .catch(() => showToast('启动失败：主控台无响应', 'error'));
}

function refreshLlm(quiet) {
    fetch('/api/llm/status')
        .then(r => r.json())
        .then(d => {
            const el = document.getElementById('llm-pill');
            if (!el) return;
            const dot = el.querySelector('.g1-dot');
            const label = el.querySelector('span');
            const ok = d.ok;
            if (dot) dot.className = 'g1-dot' + (ok ? ' on' : ' off');
            if (label) label.innerText = ok ? `${d.data.model} 就绪` : '模型未就绪';
            const sub = document.getElementById('rc-gen-sub');
            if (sub && d.data) {
                sub.innerText = ok
                    ? `本机 ${d.data.model} · ${d.data.provider} · ${d.data.latency_ms}ms`
                    : (d.msg || '模型未就绪');
            }
            if (!quiet && !ok) showToast(d.msg || '模型没连上', 'error');
            if (!quiet && ok) showToast('模型已就绪：' + d.data.model);
        })
        .catch(() => { });
}

function rcPoses() {
    // 姿势只来自动作库：.g1motion 与 36 列 rl_sar CSV 都能回放
    return (motionLibrary || []).map(m => ({
        id: m.name,
        name: m.name.replace(/\.(g1motion|csv|npy)$/i, '')
    }));
}

function rcFillPoses(selected) {
    const sel = document.getElementById('rc-pose');
    if (!sel) return;
    const list = rcPoses();
    if (!list.length) {
        sel.innerHTML = '<option value="">（动作库为空，先去「动作控制」导入）</option>';
        return;
    }
    sel.innerHTML = list.map(p => `<option value="${p.id}">${p.name}</option>`).join('');
    if (selected) {
        const hit = list.find(p => p.id === selected);
        if (hit) sel.value = selected;
    }
}

function rcGenerate(regen) {
    if (rcBusy) return;
    const text = (document.getElementById('rc-text').value || '').trim();
    if (!text) { showToast('先说一句话', 'error'); return; }
    rcBusy = true;
    const pill = document.getElementById('rc-gen-pill');
    if (pill) {
        pill.querySelector('.g1-dot').className = 'g1-dot warn';
        pill.querySelector('span').innerText = '生成中…';
    }
    fetch('/api/reception/generate', {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify({ text: text, poses: rcPoses() })
    })
        .then(r => r.json())
        .then(d => {
            rcBusy = false;
            if (!d.ok) {
                showToast(d.msg || '生成失败', 'error');
                if (pill) { pill.querySelector('.g1-dot').className = 'g1-dot off'; pill.querySelector('span').innerText = '生成失败'; }
                return;
            }
            rcTicket = d.data.ticket;
            rcRenderTicket(d.data);
            if (pill) {
                pill.querySelector('.g1-dot').className = 'g1-dot on';
                pill.querySelector('span').innerText = d.data.fallback ? '兜底生成' : '已生成';
            }
            const info = document.getElementById('rc-gen-info');
            if (info) {
                info.innerText = d.data.fallback
                    ? '本机模型没响应，用了兜底模板（记忆点=原话前 15 字）'
                    : `本机模型生成 · ${d.data.latency_ms} ms`;
            }
            showToast(regen ? '换了一个' : '作品生成好了');
        })
        .catch(() => {
            rcBusy = false;
            showToast('生成请求失败：主控台无响应', 'error');
        });
}

function rcRegenerate() { rcGenerate(true); }

function rcRenderTicket(d) {
    const t = d.ticket;
    const setText = (id, v) => { const el = document.getElementById(id); if (el) el.innerText = v; };
    setText('rcpt-id', t.id);
    setText('rcpt-time', (t.created || '').slice(0, 16));
    setText('rcpt-memory', t.memory);
    setText('rcpt-code', t.code);
    setText('rcpt-pattern', RC_PATTERN_GLYPH[t.pattern] || '✦');
    const mem = document.getElementById('rc-memory');
    if (mem) mem.value = t.memory;
    const rep = document.getElementById('rc-reply');
    if (rep) rep.value = d.reply || '';
    const pat = document.getElementById('rc-pattern');
    if (pat) pat.value = t.pattern;
    rcFillPoses(t.pose);
}

function rcCurrentTicket() {
    if (!rcTicket) return null;
    // 以输入框里的最新内容为准
    const mem = document.getElementById('rc-memory');
    const pat = document.getElementById('rc-pattern');
    const pose = document.getElementById('rc-pose');
    return {
        ...rcTicket,
        memory: mem ? mem.value.trim() || rcTicket.memory : rcTicket.memory,
        pattern: pat ? pat.value : rcTicket.pattern,
        pose: pose ? pose.value : rcTicket.pose,
    };
}

function rcSpeak() {
    const t = rcCurrentTicket();
    if (!t) return showToast('先点「生成作品」', 'error');
    fetch('/api/sensors/tts', {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify({ text: t.memory })
    })
        .then(r => r.json())
        .then(d => showToast(d.msg || (d.ok ? '机器人已播报' : '播报失败'), d.ok ? 'success' : 'error'))
        .catch(() => showToast('播报请求失败', 'error'));
}

function rcPose() {
    const t = rcCurrentTicket();
    if (!t) return showToast('先点「生成作品」', 'error');
    if (!t.pose) return showToast('动作库是空的，先去「动作控制」导入一个动作', 'error');
    const speed = parseFloat((document.getElementById('motion-speed') || {}).value || '0.2');
    fetch('/api/motion/play', {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify({ name: t.pose, speed: speed, mode: 'arm_sdk' })
    })
        .then(r => r.json())
        .then(d => showToast(d.msg || (d.ok ? '机器人开始摆姿势' : '失败'), d.ok ? 'success' : 'error'))
        .catch(() => showToast('回放请求失败', 'error'));
}

function rcCapture() {
    const t = rcCurrentTicket();
    if (!t) return showToast('先点「生成作品」', 'error');
    const url = '/api/sensors/video.jpg?ts=' + Date.now();
    fetch(url)
        .then(r => { if (!r.ok) throw new Error('no frame'); return r.blob(); })
        .then(blob => {
            const a = document.createElement('a');
            a.href = URL.createObjectURL(blob);
            a.download = `剪影_${t.id.replace('#', '')}.jpg`;
            a.click();
            setTimeout(() => URL.revokeObjectURL(a.href), 3000);
            showToast('已抓取当前画面（剪影轮廓需在幕布场景下才明显）');
        })
        .catch(() => showToast('取画面失败：传感器桥未启动或没有视频源', 'error'));
}

function rcSaveTicket(t) {
    return fetch('/api/reception/ticket', {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify({ ticket: t })
    }).then(r => r.json());
}

function rcPrint() {
    const t = rcCurrentTicket();
    if (!t) return showToast('先点「生成作品」', 'error');
    rcSaveTicket(t).then(() => loadReceptionToday()).catch(() => { });

    const glyph = RC_PATTERN_GLYPH[t.pattern] || '✦';
    const html = `<!doctype html><html><head><meta charset="utf-8"><title>创作凭证 ${t.id}</title>
<style>
@page { size: 58mm auto; margin: 3mm; }
body { font-family: "Microsoft YaHei", sans-serif; width: 52mm; margin: 0 auto; color:#000; }
.c { text-align:center; }
.t { font-size: 12px; font-weight: 700; letter-spacing: .5px; }
.s { font-size: 9px; color:#333; margin-top:2px; }
hr { border:0; border-top:1px dashed #000; margin:5px 0; }
.row { display:flex; justify-content:space-between; font-size:9.5px; margin:2px 0; }
.mem { font-size: 12px; font-weight:700; text-align:center; line-height:1.5; margin:6px 0; }
.pat { font-size: 26px; text-align:center; margin:2px 0 6px; }
.lab { font-size: 8.5px; text-align:center; }
.code { font-size: 18px; font-weight:800; letter-spacing:3px; text-align:center; margin:2px 0 6px; }
.foot { font-size: 8.5px; text-align:center; line-height:1.5; }
</style></head><body>
<div class="c t">G1 校园数字共创</div>
<div class="c s">· 专属创作凭证 ·</div>
<hr>
<div class="row"><span>作品编号</span><span>${t.id}</span></div>
<div class="row"><span>完成时间</span><span>${(t.created || '').slice(0, 16)}</span></div>
<hr>
<div class="mem">${t.memory}</div>
<div class="pat">${glyph}</div>
<hr>
<div class="lab">随机礼品数字码</div>
<div class="code">${t.code}</div>
<div class="foot">凭此码到兑奖台兑换<br>3D 打印纪念品一枚</div>
</body></html>`;
    const w = window.open('', '_blank', 'width=360,height=640');
    if (!w) return showToast('浏览器拦截了打印窗口，请允许弹窗', 'error');
    w.document.write(html);
    w.document.close();
    setTimeout(() => { try { w.focus(); w.print(); } catch (e) { } }, 400);
    showToast('已送去打印');
}

function loadReceptionToday() {
    fetch('/api/reception/today')
        .then(r => r.json())
        .then(d => {
            const list = document.getElementById('rc-today-list');
            const cnt = document.getElementById('rc-today-count');
            if (!d.ok || !list) return;
            const rows = d.data.tickets || [];
            if (cnt) cnt.innerText = rows.length + ' 张';
            if (!rows.length) {
                list.innerHTML = '<div class="g1-sub">还没有出票</div>';
                return;
            }
            list.innerHTML = rows.slice().reverse().map(t => `
                <div class="row" style="cursor:pointer" title="点击去核销这个礼品码"
                     onclick="gotoRedeem('${t.code}')">
                    <span>${t.id} · ${t.memory}</span>
                    <b>${t.code}</b>
                </div>`).join('');
        })
        .catch(() => { });
}

function gotoRedeem(code) {
    switchTab('redeem');
    setTimeout(() => {
        const inp = document.getElementById('redeem-input');
        if (inp) { inp.value = code; inp.focus(); inp.select(); }
        showToast('已填入礼品码 ' + code + '，点「立即核销」完成兑换');
    }, 200);
}


/* ==================================================================
   虚拟形象与开机画面控制
   ================================================================== */
let _avatarState = { config: {}, assets: {} };
let _bootTimer = null;
let _bootProgressTimer = null;

function initAvatarSystem() {
    fetch('/api/avatar/info')
        .then(r => r.json())
        .then(res => {
            if (!res.ok || !res.data) return;
            _avatarState = res.data;
            applyAvatarAssets();
            const cfg = _avatarState.config || {};
            const stage = document.getElementById('mascot-stage');
            if (stage) stage.style.display = cfg.enabled === false ? 'none' : 'flex';
            if (cfg.enabled !== false && cfg.boot_enabled !== false && !sessionStorage.getItem('shiqian_boot_shown')) {
                sessionStorage.setItem('shiqian_boot_shown', '1');
                playBootSplash();
            }
        })
        .catch(() => {});
}

function applyAvatarAssets() {
    const a = (_avatarState && _avatarState.assets) || {};
    const cfg = (_avatarState && _avatarState.config) || {};
    const icon = document.getElementById('sidebar-avatar-img');
    if (icon && a.icon_url) icon.src = a.icon_url;
    const hero = document.getElementById('mascot-hero-img');
    if (hero && a.hero_url) hero.src = a.hero_url;
    const fav = document.getElementById('app-favicon');
    if (fav && a.icon_url) fav.href = a.icon_url;
    const nm = document.getElementById('mascot-name');
    if (nm && cfg.name) nm.innerText = `${cfg.name} · 虚拟看板`;
}

function playBootSplash() {
    const overlay = document.getElementById('boot-splash');
    const video = document.getElementById('boot-video');
    const bar = document.getElementById('boot-bar-fill');
    const pctEl = document.getElementById('boot-pct-text');
    const statusEl = document.getElementById('boot-status-text');
    const a = (_avatarState && _avatarState.assets) || {};
    const cfg = (_avatarState && _avatarState.config) || {};
    if (!overlay || !video || !a.boot_url) return;

    const duration = Math.max(1500, parseInt(cfg.boot_duration_ms) || 4200);
    video.src = a.boot_url;
    video.currentTime = 0;
    overlay.classList.remove('boot-hidden');
    overlay.setAttribute('aria-hidden', 'false');
    video.play().catch(() => {});

    const t0 = Date.now();
    if (_bootProgressTimer) clearInterval(_bootProgressTimer);
    _bootProgressTimer = setInterval(() => {
        const p = Math.min(100, Math.round(((Date.now() - t0) / duration) * 100));
        if (bar) bar.style.width = p + '%';
        if (pctEl) pctEl.innerText = p + '%';
        if (statusEl) {
            if (p < 40) statusEl.innerText = '正在唤醒时迁主控台...';
            else if (p < 85) statusEl.innerText = '正在检查本地桥接与机器人状态...';
            else statusEl.innerText = '准备就绪，欢迎回来！';
        }
    }, 80);

    if (_bootTimer) clearTimeout(_bootTimer);
    _bootTimer = setTimeout(dismissBootSplash, duration);
}

function replayBootSplash() {
    if (!(_avatarState && _avatarState.assets && _avatarState.assets.boot_url)) {
        fetch('/api/avatar/info').then(r => r.json()).then(res => {
            if (res.ok && res.data) {
                _avatarState = res.data;
                applyAvatarAssets();
                playBootSplash();
            }
        });
        return;
    }
    playBootSplash();
}

function dismissBootSplash() {
    const overlay = document.getElementById('boot-splash');
    const video = document.getElementById('boot-video');
    if (_bootTimer) { clearTimeout(_bootTimer); _bootTimer = null; }
    if (_bootProgressTimer) { clearInterval(_bootProgressTimer); _bootProgressTimer = null; }
    if (overlay) {
        overlay.classList.add('boot-hidden');
        overlay.setAttribute('aria-hidden', 'true');
    }
    if (video) {
        try { video.pause(); } catch (e) {}
    }
}

function updateMascotFromStatus(st) {
    const wrap = document.getElementById('mascot-avatar-wrap');
    const mood = document.getElementById('mascot-mood-pill');
    const bubble = document.getElementById('mascot-bubble');
    if (!wrap || !mood || !bubble || !st) return;

    wrap.classList.remove('mascot-ring-ready', 'mascot-ring-warn');
    if (st.sensor && st.sensor.ready) {
        wrap.classList.add('mascot-ring-ready');
        mood.innerText = '在线就绪';
        mood.style.background = '#ECF3EE';
        mood.style.color = '#254030';
        bubble.innerText = `「机器人在线就绪啦！当前传感器频率 ${st.sensor.hz || 0} Hz，随时可以开始交互或动作回放~」`;
    } else if ((st.sensor && st.sensor.bridge) || (st.motion && st.motion.bridge)) {
        wrap.classList.add('mascot-ring-warn');
        mood.innerText = '等待机器人';
        mood.style.background = '#FEF3C7';
        mood.style.color = '#92400E';
        const reason = (st.motion && st.motion.not_ready_reason) || (st.sensor && st.sensor.not_ready_reason) || '机器人未就绪';
        bubble.innerText = `「桥接进程已经起来了，不过还没完全连通机器人（${reason}），请检查网线与电源哦。」`;
    } else {
        mood.innerText = '待命中';
        mood.style.background = '#ECF3EE';
        mood.style.color = '#254030';
        bubble.innerText = '「你好呀，我是时迁！点击右上角一键启动系统，或去系统设置里检测 Bridge Python 吧。」';
    }
}

function uploadAvatarAsset(slot, input) {
    const file = input && input.files && input.files[0];
    if (!file) return;
    const fd = new FormData();
    fd.append('file', file);
    showToast(`正在上传 ${slot} 素材...`);
    fetch(`/api/avatar/upload?slot=${encodeURIComponent(slot)}`, {
        method: 'POST',
        body: fd
    })
        .then(r => r.json())
        .then(res => {
            if (res.ok) {
                if (!_avatarState.assets) _avatarState.assets = {};
                _avatarState.assets = res.data || _avatarState.assets;
                applyAvatarAssets();
                showToast('形象素材已更新并生效！');
            } else {
                showToast(res.msg || '上传失败', 'error');
            }
        })
        .catch(() => showToast('上传请求失败', 'error'));
}

/* ==================================================================
   Promise 主控台 (:7100) 跨端桥接、顶部栏状态灯与快捷远程操控
   ================================================================== */
let _latestPromiseSnap = null;
let _latestTailscaleIps = [];

function resolveCrossDeviceUrl(rawUrl) {
    if (!rawUrl) return 'http://127.0.0.1:7100/dev';
    try {
        const u = new URL(rawUrl, window.location.origin);
        const viewerHost = window.location.hostname;
        const viewerIsRemote = viewerHost && viewerHost !== '127.0.0.1' && viewerHost !== 'localhost' && viewerHost !== '::1';
        if (viewerIsRemote && (u.hostname === '127.0.0.1' || u.hostname === 'localhost')) {
            u.hostname = viewerHost;
        }
        return u.toString();
    } catch (e) {
        return rawUrl;
    }
}

function updateAuthAndNetworkBadges(auth) {
    if (!auth) return;
    const port = window.location.port || '5000';
    const bindLabel = document.getElementById('prm-bind-label');
    if (bindLabel) {
        bindLabel.innerText = `${auth.bind_host || '127.0.0.1'}:${port}`;
    }

    const tsIps = auth.local_tailscale_ips || [];
    _latestTailscaleIps = tsIps;
    const tsChip = document.getElementById('prm-ts-chip');
    const tsText = document.getElementById('prm-ts-ip-text');
    if (tsChip && tsText) {
        if (tsIps.length > 0) {
            tsChip.style.display = 'inline-flex';
            tsText.innerText = `${tsIps[0]}:${port}`;
        } else {
            tsChip.style.display = 'none';
        }
    }

    const tsTargetWrap = document.getElementById('prm-ts-target-chips');
    if (tsTargetWrap) {
        tsTargetWrap.innerHTML = tsIps.map(ip =>
            `<button type="button" class="prm-chip-btn" onclick="switchPromiseTargetUrl('http://${ip}:7100')">Tailscale ${ip}:7100</button>`
        ).join('');
    }

    const hasSessionTok = !!(sessionStorage.getItem(_SHIQIAN_TOKEN_STORAGE_KEY) || '').trim();
    const badge = document.getElementById('prm-auth-badge');
    if (badge) {
        if (auth.token_configured) {
            badge.innerText = hasSessionTok ? `${auth.header} 已就绪` : `需验证 ${auth.header}`;
            badge.style.background = hasSessionTok ? '#ecfdf5' : '#fef3c7';
            badge.style.color = hasSessionTok ? '#065f46' : '#92400e';
        } else if (auth.remote_client) {
            badge.innerText = `⚠️ 服务端未配 ${auth.token_env}`;
            badge.style.background = '#fee2e2';
            badge.style.color = '#b91c1c';
        } else {
            badge.innerText = `本机回环 · 远程需 ${auth.token_env}`;
            badge.style.background = '#f1f5f9';
            badge.style.color = '#475569';
        }
    }

    const envHint = document.getElementById('promise-token-env-hint');
    if (envHint) {
        envHint.innerText = auth.token_configured
            ? `已检测到环境变量 ${auth.token_env}（明文不落盘）`
            : `ℹ️ 当前未设置环境变量 ${auth.token_env}（本机可用，跨设备远程操控已自动锁定）`;
        envHint.className = 'text-xs font-medium ' + (auth.token_configured ? 'text-emerald-600' : 'text-slate-500');
    }
}

function refreshPromiseStatus(manual = false) {
    fetch('/api/promise/status')
        .then(r => r.json())
        .then(res => {
            if (!res || !res.data) return;
            _latestPromiseSnap = res.data;
            renderPromiseStatus(res.data);
            if (manual) {
                showToast(res.msg || (res.data.connected ? 'Promise 在线' : 'Promise 未连通'), res.data.connected ? 'success' : 'error');
            }
        })
        .catch(() => {});
}

function renderPromiseStatus(snap) {
    const pill = document.getElementById('promise-status-pill');
    const dot = document.getElementById('promise-status-dot');
    const label = document.getElementById('promise-status-label');
    const directLink = document.getElementById('promise-direct-link');
    const mobileLink = document.getElementById('promise-mobile-link');
    const targetInp = document.getElementById('prm-target-url');
    const teleLine = document.getElementById('prm-telemetry-line');

    if (directLink && snap.ui_url) directLink.href = resolveCrossDeviceUrl(snap.ui_url);
    if (mobileLink && snap.mobile_url) mobileLink.href = resolveCrossDeviceUrl(snap.mobile_url);
    if (targetInp && document.activeElement !== targetInp && snap.url) {
        targetInp.value = snap.url;
    }

    const p = snap.promise || {};
    const frozen = !!p.emergency_frozen;
    let hostShort = '127.0.0.1:7100';
    try { hostShort = new URL(snap.url).host; } catch (e) {}

    if (pill && dot && label) {
        if (!snap.enabled) {
            pill.className = 'prm-pill offline';
            dot.className = 'prm-dot offline';
            label.innerText = 'Promise 已禁用';
        } else if (snap.connected && frozen) {
            pill.className = 'prm-pill frozen';
            dot.className = 'prm-dot frozen';
            label.innerText = `Promise 紧急冻结 · ${hostShort}`;
        } else if (snap.connected) {
            pill.className = 'prm-pill online';
            dot.className = 'prm-dot online';
            const ms = snap.latency_ms !== null && snap.latency_ms !== undefined ? ` · ${snap.latency_ms}ms` : '';
            label.innerText = `Promise 在线 (${hostShort}${ms})`;
        } else {
            pill.className = 'prm-pill offline';
            dot.className = 'prm-dot offline';
            label.innerText = `Promise 离线 (${hostShort})`;
        }
    }

    if (teleLine) {
        if (snap.connected) {
            const ag = p.agent_states || {};
            const jy = ag.jinyan || 'idle';
            const xl = ag.xingluo || 'idle';
            const auditTxt = p.audit_chain_valid !== false ? '审计链完整' : '审计链异常';
            const freezeTxt = frozen ? ' · ⚠️ 紧急冻结中' : '';
            const batchTxt = (p.batches_count !== null && p.batches_count !== undefined) ? ` · 批次 ${p.batches_count}` : '';
            teleLine.innerText = `节点 ${snap.url} 在线（${snap.latency_ms || 0}ms）｜瑾妍: ${jy} · 星落: ${xl} · ${auditTxt}${batchTxt}${freezeTxt}`;
        } else {
            teleLine.innerText = `节点 ${snap.url || 'http://127.0.0.1:7100'} 未连接：${snap.error || '服务未启动'}（可先双击桌面 Promise_Workbench 启动）`;
        }
    }
}

function togglePromiseDrawer() {
    const drawer = document.getElementById('promise-drawer');
    const btn = document.getElementById('promise-drawer-btn');
    if (!drawer) return;
    const isOpen = drawer.classList.toggle('open');
    if (btn) btn.innerHTML = isOpen ? '<span>收起操控 ▴</span>' : '<span>远程操控 ▾</span>';
    if (isOpen) refreshPromiseStatus(false);
}

function saveSessionBridgeToken() {
    const inp = document.getElementById('prm-session-token');
    if (!inp) return;
    const val = inp.value.trim();
    if (!val) {
        showToast('请输入 X-Shiqian-Token 口令', 'error');
        return;
    }
    sessionStorage.setItem(_SHIQIAN_TOKEN_STORAGE_KEY, val);
    inp.value = '';
    inp.placeholder = '已载入当前会话口令（仅驻留内存，关闭标签页自动销毁）';
    showToast('X-Shiqian-Token 会话口令已生效');
    checkHealth();
}

function clearSessionBridgeToken() {
    sessionStorage.removeItem(_SHIQIAN_TOKEN_STORAGE_KEY);
    const inp = document.getElementById('prm-session-token');
    if (inp) {
        inp.value = '';
        inp.placeholder = '输入 X-Shiqian-Token 会话口令（仅存浏览器内存，不落盘）';
    }
    showToast('已清除当前浏览器会话口令');
    checkHealth();
}

function copyTailscaleConsoleUrl() {
    if (!_latestTailscaleIps.length) return;
    const port = window.location.port || '5000';
    const url = `http://${_latestTailscaleIps[0]}:${port}`;
    if (navigator.clipboard && navigator.clipboard.writeText) {
        navigator.clipboard.writeText(url).then(() => showToast('已复制跨端访问地址：' + url));
    } else {
        prompt('复制跨端访问地址：', url);
    }
}

function switchPromiseTargetUrl(presetUrl) {
    const inp = document.getElementById('prm-target-url');
    const targetUrl = (presetUrl || (inp && inp.value) || '').trim();
    if (!targetUrl) {
        showToast('请输入 Promise 主控台地址', 'error');
        return;
    }
    fetch('/api/promise/control', {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify({ action: 'set_url', url: targetUrl })
    })
        .then(r => r.json())
        .then(res => {
            const resLine = document.getElementById('prm-last-result');
            if (resLine) resLine.innerText = res.msg || '';
            if (res.ok) {
                if (res.data) renderPromiseStatus(res.data);
                if (currentTab === 'settings') loadConfigToForm();
                showToast(res.msg || '目标地址已切换');
            } else {
                showToast(res.msg || '切换失败', 'error');
            }
        })
        .catch(() => showToast('切换目标请求失败', 'error'));
}

function fillPromisePreset(text) {
    const inp = document.getElementById('prm-cmd-input');
    if (inp) {
        inp.value = text;
        inp.focus();
    }
}

function checkPromiseNow() {
    const resLine = document.getElementById('prm-last-result');
    if (resLine) resLine.innerText = '正在向 Promise 发起实时状态检查...';
    fetch('/api/promise/control', {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify({ action: 'status' })
    })
        .then(r => r.json())
        .then(res => {
            if (res.data) renderPromiseStatus(res.data);
            if (resLine) resLine.innerText = `[${new Date().toLocaleTimeString()}] ${res.msg || ''}`;
            showToast(res.msg || '状态检查完成', res.ok ? 'success' : 'error');
        })
        .catch(() => showToast('Promise 状态检查请求失败', 'error'));
}

function sendPromiseTask() {
    const inp = document.getElementById('prm-cmd-input');
    const targetSel = document.getElementById('prm-cmd-target');
    const resLine = document.getElementById('prm-last-result');
    const command = (inp && inp.value || '').trim();
    const target = (targetSel && targetSel.value) || 'agent.jinyan';
    if (!command) {
        showToast('请输入要发送给 Promise 的任务指令', 'error');
        if (inp) inp.focus();
        return;
    }
    if (resLine) resLine.innerText = `正在向 ${target} 发送指令...`;
    fetch('/api/promise/control', {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify({ action: 'task', target, command })
    })
        .then(r => r.json())
        .then(res => {
            if (resLine) resLine.innerText = `[${new Date().toLocaleTimeString()}] ${res.msg || ''}`;
            if (res.ok) {
                if (inp) inp.value = '';
                showToast(res.msg || '任务指令已送达 Promise');
                refreshPromiseStatus(false);
            } else {
                showToast(res.msg || '指令发送失败', 'error');
            }
        })
        .catch(() => showToast('指令发送异常', 'error'));
}

function triggerPromiseEmergencyStop(alsoLocal = false) {
    const tip = alsoLocal
        ? '确定要执行【双端联动急停】吗？\n将同时紧急冻结 Promise 主控台 (:7100) 并停止本机时迁全部机器人桥接模块！'
        : '确定要向 Promise 主控台 (:7100) 发送【紧急停止】指令吗？';
    if (!confirm(tip)) return;
    const resLine = document.getElementById('prm-last-result');
    fetch('/api/promise/control', {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify({
            action: 'emergency_stop',
            also_stop_local: !!alsoLocal,
            reason: alsoLocal ? 'dual_emergency_stop_from_shiqian' : 'remote_emergency_stop_from_shiqian'
        })
    })
        .then(r => r.json())
        .then(res => {
            if (resLine) resLine.innerText = `[${new Date().toLocaleTimeString()}] ${res.msg || ''}`;
            showToast(res.msg || (res.ok ? '已执行紧急停止' : '紧急停止执行异常'), res.ok ? 'success' : 'error');
            checkHealth();
        })
        .catch(() => showToast('紧急停止请求异常', 'error'));
}

function initPromiseBridgeUI() {
    const inp = document.getElementById('prm-session-token');
    if (inp && (sessionStorage.getItem(_SHIQIAN_TOKEN_STORAGE_KEY) || '').trim()) {
        inp.placeholder = '已载入当前会话口令（仅驻留内存，关闭标签页自动销毁）';
    }
    refreshPromiseStatus(false);
}

window.addEventListener('DOMContentLoaded', () => {
    initAvatarSystem();
    initPromiseBridgeUI();
    plInitDefaultSteps();
});

// ======================================================================
// 2026-12-22 新增：全流程运控与户外轻步规划前端控制逻辑
// ======================================================================
let _plannerTimer = null;
let _plannerPresets = [];
let _plannerSteps = [];

let _estopInFlight = false;

function _estopBanner(kind, text) {
    const b = document.getElementById('estop-result-banner');
    if (!b) return;
    b.className = 'estop-result ' + kind;
    b.textContent = text;
    b.style.display = 'flex';
    clearTimeout(b._hideTimer);
    if (kind === 'ok') b._hideTimer = setTimeout(() => { b.style.display = 'none'; }, 6000);
}

function setEstopLatchedUI(latched) {
    const bar = document.getElementById('estop-latch-bar');
    if (bar) bar.style.display = latched ? 'flex' : 'none';
    document.body.classList.toggle('estop-latched', !!latched);
}

async function triggerGlobalRobotEstop() {
    // 立即给出反馈（乐观提示），结果回来后再显示各桥真实状态
    _estopBanner('pending', '⏹ 正在急停…');
    const fb = document.getElementById('pl-ctrl-feedback');
    if (fb) fb.textContent = '⏹ 正在急停…';
    setEstopLatchedUI(true);
    if (_estopInFlight) return;   // 连按只发一次，避免重复请求堆积
    _estopInFlight = true;
    const t0 = performance.now();
    try {
        const r = await fetch('/api/robot/estop', {
            method: 'POST',
            headers: { 'Content-Type': 'application/json' },
            body: '{}'
        });
        let d = {};
        try { d = await r.json(); } catch (e) { d = {}; }
        const ms = Math.round(performance.now() - t0);
        if (r.ok && d.ok) {
            _estopBanner('ok', '✓ ' + (d.msg || '全局急停已触发') + '（往返 ' + ms + 'ms）');
            showToast(d.msg || '全局急停已触发（StopMove，未卸力）', 'success');
        } else {
            const why = d.msg || ('HTTP ' + r.status);
            _estopBanner('fail', '急停未确认：' + why + '（往返 ' + ms + 'ms）');
            showToast('⚠ 急停未确认：' + why, 'error');
        }
        if (fb) fb.textContent = d.msg || '全局急停已触发';
        setEstopLatchedUI(d.estop_latched !== false);
        refreshRobotPlanner(true);
    } catch (e) {
        _estopBanner('fail', '⚠ 急停请求失败：' + e + ' —— 请立即使用遥控器/机身急停！');
        showToast('全局急停请求失败：' + e, 'error');
    } finally {
        _estopInFlight = false;
    }
}

async function releaseConsoleEstop() {
    try {
        const r = await fetch('/api/robot/estop/release', {
            method: 'POST', headers: { 'Content-Type': 'application/json' }, body: '{}'
        });
        const d = await r.json();
        if (d.ok) {
            setEstopLatchedUI(false);
            const b = document.getElementById('estop-result-banner');
            if (b) b.style.display = 'none';
            showToast(d.msg || '已解除急停锁定', 'success');
        } else {
            showToast(d.msg || '解除急停失败', 'error');
        }
        refreshRobotPlanner(true);
    } catch (e) {
        showToast('解除急停请求失败：' + e, 'error');
    }
}

// 全局键盘急停：捕获阶段监听，Esc 在输入框里也生效；空格仅在非输入控件时生效
(function installGlobalEstopHotkeys() {
    const isTyping = (el) => {
        if (!el) return false;
        const tag = (el.tagName || '').toLowerCase();
        return tag === 'input' || tag === 'textarea' || tag === 'select' || el.isContentEditable;
    };
    window.addEventListener('keydown', (e) => {
        if (e.repeat || e.ctrlKey || e.metaKey || e.altKey) return;
        const key = e.key;
        if (key === 'Escape' || key === 'Esc') {
            e.preventDefault();
            triggerGlobalRobotEstop();
        } else if ((key === ' ' || key === 'Spacebar' || e.code === 'Space') && !isTyping(e.target)) {
            e.preventDefault();   // 防止页面滚动 / 触发当前聚焦按钮
            triggerGlobalRobotEstop();
        }
    }, true);
})();

// 不在运控页时也定期同步急停锁定状态（轻量，仅读主控台聚合状态）
setInterval(() => { if (currentTab !== 'planner') refreshRobotPlanner(false, true); }, 2500);

function startPlannerPolling() {
    refreshRobotPlanner(true);
    if (_plannerTimer) return;
    _plannerTimer = setInterval(() => refreshRobotPlanner(false), 800);
}

function stopPlannerPolling() {
    if (_plannerTimer) {
        clearInterval(_plannerTimer);
        _plannerTimer = null;
    }
}

function _plSetText(id, txt) {
    const el = document.getElementById(id);
    if (el) el.textContent = txt;
}

let _plannerRefreshing = false;
let _plannerRefreshPending = false;

async function refreshRobotPlanner(fresh, background) {
    // 防重叠：上一次还没回来就不再发新请求；期间若有人要求刷新，结束后补一次
    if (_plannerRefreshing) {
        if (!background) _plannerRefreshPending = true;
        return;
    }
    _plannerRefreshing = true;
    try {
        const r = await fetch('/api/robot/overview' + (fresh ? '?fresh=1' : ''));
        const d = await r.json();
        const f = d.fsm || {};
        const body = f.body || {};
        const diag = f.diag || {};
        const nav5020 = d.nav5020 || {};
        const nav = nav5020.nav || {};
        const pl = (d.plan && d.plan.state) ? d.plan.state : {};
        if (typeof d.estop_latched === 'boolean') setEstopLatchedUI(d.estop_latched);
        if (d.plan && Array.isArray(d.plan.presets) && d.plan.presets.length) {
            _plannerPresets = d.plan.presets;
            const pSel = document.getElementById('pl-preset-sel');
            if (pSel) {
                const curVal = pSel.value;
                const sig = _plannerPresets.map(p => `${p.id}|${p.name}`).join(';;');
                if (pSel.dataset.sig !== sig) {
                    pSel.innerHTML = '';
                    _plannerPresets.forEach(p => {
                        const opt = document.createElement('option');
                        opt.value = p.id;
                        opt.textContent = p.name || p.id;
                        pSel.appendChild(opt);
                    });
                    pSel.dataset.sig = sig;
                    if (curVal && _plannerPresets.some(p => p.id === curVal)) {
                        pSel.value = curVal;
                    }
                }
            }
            if (!_plannerSteps.length) plLoadPreset();
        }

        const fsmVal = f.fsm;
        _plSetText('pl-m-fsm', fsmVal != null ? `${fsmVal} · ${f.fsm_name || ''}` : '未读到');
        _plSetText('pl-m-knee', body.knee_tau != null ? `${Number(body.knee_tau).toFixed(2)} N·m` : '—');
        _plSetText('pl-m-tilt', body.tilt_deg != null ? `${Number(body.tilt_deg).toFixed(1)}°` : '—');
        const soc = body.soc != null ? body.soc : ((d.sensor && d.sensor.battery) ? d.sensor.battery.soc : null);
        _plSetText('pl-m-soc', soc != null ? `${soc}%` : '—');
        const sw = f.swing_height != null ? Number(f.swing_height).toFixed(3) + 'm' : '—';
        const armTxt = f.arm_sdk_active === true ? '占用(true)' : (f.arm_sdk_active === false ? '空闲' : '—');
        _plSetText('pl-m-arm', `${armTxt} / ${sw}`);
        const navRun = nav5020.running ? (nav5020.dry ? '干跑' : '真走') : '未启';
        const estopTxt = nav.estop ? '急停锁存' : '正常';
        _plSetText('pl-m-nav', `${navRun} · ${estopTxt}`);
        _plSetText('pl-diag-msg', diag.msg || f.msg || '等待机器人状态…');

        const pill = document.getElementById('pl-fsm-pill');
        if (pill) {
            const okWalk = !!diag.can_walk;
            pill.className = 'g1-pill ' + (okWalk ? 'ok' : (fsmVal != null ? 'warn' : ''));
            const sp = pill.querySelector('span');
            if (sp) sp.textContent = fsmVal != null ? `FSM ${fsmVal} · ${okWalk ? '可运动' : '静态'}` : 'FSM 未知';
        }

        const pPill = document.getElementById('pl-plan-pill');
        if (pPill) {
            pPill.textContent = pl.active ? `执行中 ${pl.step_idx}/${pl.total}` : '空闲';
        }
        if (pl.last_msg) _plSetText('pl-plan-msg', pl.last_msg);

        const navBadge = document.getElementById('pl-nav-badge');
        if (navBadge) {
            navBadge.textContent = !nav5020.ok ? '5020 未启动' :
                (nav5020.running ? ((nav5020.dry ? '干跑中' : '真走中') + (nav.estop ? ' · 急停锁存' : '')) : '已就绪(未启建图)');
        }
        const navSum = document.getElementById('pl-nav-summary');
        if (navSum) {
            if (!nav5020.ok) {
                navSum.style.color = '';
                navSum.textContent = '导航台 5020 未启动，点击右侧「干跑启动建图」或「真走启动」会自动拉起（黑白探测图仍实时运行）。';
            } else if (!nav5020.running) {
                navSum.style.color = '';
                navSum.textContent = '导航台 5020 已在线，尚未启动建图/导航。';
            } else {
                const pose = Array.isArray(nav.pose) ? nav.pose.join(', ') : '—';
                const pt = nav5020.patrol ? `${nav5020.patrol.state} (${nav.profile || nav5020.profile || 'ultra_safe_test'})` : '待命';
                const rsn = nav.shell_reason || nav.msg || '';
                const stalled = (!nav5020.dry && nav.state === 'navigating' && Math.abs(nav.v || 0) < 0.005 && Math.abs(nav.w || 0) < 0.01 && rsn);
                navSum.style.color = stalled ? '#dc2626' : '';
                navSum.textContent = `FSM=${nav.fsm ?? '—'} · 状态=${nav.state || '—'} · 档位=${nav.profile || '—'} · 速度=(${nav.v || 0},${nav.w || 0}) · 实发=${nav.n_cmd || 0} · 位姿=(${pose}) · 巡逻=${pt}` +
                    (rsn ? ` · ${stalled ? '⛔拦停原因：' : ''}${rsn}` : '');
            }
        }
        plUpdatePatrolConsole(nav5020, d.lidar_detections);
    } catch (e) {
        _plSetText('pl-diag-msg', '状态刷新失败：' + e);
    } finally {
        _plannerRefreshing = false;
        if (_plannerRefreshPending) {
            _plannerRefreshPending = false;
            setTimeout(() => refreshRobotPlanner(false), 0);
        }
    }
}

async function plBringup(targetMode) {
    const label = targetMode === 'run' ? '奔跑模式 (FSM 801) + 轻步态' : '站立平衡 (FSM 200) + 轻步态';
    if (!confirm(`确认执行「一键起立 → ${label}」？\n\n安全确认：\n① 机器人处于安全平整场地（或吊架保护下）\n② 若当前为 FSM=0/1，仅确认膝力矩 <1.0 N·m（未承重）才经阻尼中转起立\n③ 站立中绝不发 Damp，起立后自动套用最小速档 0 + 低抬脚轻步态`)) return;
    _plSetText('pl-ctrl-feedback', '⏳ 正在执行起立流程（可能需要 5~18 秒，请勿重复点击）…');
    try {
        const r = await fetch('/api/robot/bringup', {
            method: 'POST',
            headers: { 'Content-Type': 'application/json' },
            body: JSON.stringify({ target_mode: targetMode, apply_gentle: true })
        });
        const d = await r.json();
        _plSetText('pl-ctrl-feedback', (d.ok ? '✓ ' : '⚠ ') + (d.msg || '完成'));
        showToast(d.msg || (d.ok ? '起立就绪' : '起立未完成'), d.ok ? 'success' : 'error');
        refreshRobotPlanner(true);
    } catch (e) {
        _plSetText('pl-ctrl-feedback', '✗ 起立请求失败：' + e);
    }
}

async function plSwitchFsm(mode) {
    if (mode !== 'stop') {
        const nm = mode === 'run' ? '奔跑模式 (FSM 801)' : '站立平衡 (FSM 200)';
        if (!confirm(`确认切换到「${nm}」并套用最小速档轻步态？`)) return;
    }
    _plSetText('pl-ctrl-feedback', '⏳ 正在下发模式指令…');
    try {
        const r = await fetch('/api/robot/fsm', {
            method: 'POST',
            headers: { 'Content-Type': 'application/json' },
            body: JSON.stringify({ mode })
        });
        const d = await r.json();
        _plSetText('pl-ctrl-feedback', (d.ok ? '✓ ' : '⚠ ') + (d.msg || ''));
        showToast(d.msg || (d.ok ? '切换完成' : '切换未生效'), d.ok ? 'success' : 'error');
        refreshRobotPlanner(true);
    } catch (e) {
        _plSetText('pl-ctrl-feedback', '✗ 模式切换失败：' + e);
    }
}

async function plApplyGentleGait() {
    _plSetText('pl-ctrl-feedback', '⏳ 正在同步宇树官方标准步态（速档 1 + 抬脚 0.06m + 静站平衡 0）…');
    try {
        const r = await fetch('/api/motion/gait_profile', {
            method: 'POST',
            headers: { 'Content-Type': 'application/json' },
            body: JSON.stringify({ swing_height: 0.06, speed_mode: 1, balance_mode: 0 })
        });
        const d = await r.json();
        _plSetText('pl-ctrl-feedback', (d.ok ? '✓ ' : '⚠ ') + (d.msg || '已同步官方标准步态'));
        showToast(d.msg || '已同步官方标准步态', d.ok ? 'success' : 'error');
        refreshRobotPlanner(true);
    } catch (e) {
        _plSetText('pl-ctrl-feedback', '✗ 步态下发失败：' + e);
    }
}

async function plReleaseArmSdk() {
    try {
        const r = await fetch('/api/robot/arm_sdk_release', { method: 'POST', headers: { 'Content-Type': 'application/json' }, body: '{}' });
        const d = await r.json();
        _plSetText('pl-ctrl-feedback', (d.ok ? '✓ ' : '⚠ ') + (d.msg || ''));
        refreshRobotPlanner(true);
    } catch (e) {
        _plSetText('pl-ctrl-feedback', '✗ 释放 arm_sdk 失败：' + e);
    }
}

async function plMoveStep(direction) {
    const dry = !!(document.getElementById('pl-step-dry') && document.getElementById('pl-step-dry').checked);
    const dist = Math.max(0.2, Math.min(2.5, Number(document.getElementById('pl-step-dist')?.value || 0.6)));
    const deg = Math.max(15, Math.min(180, Number(document.getElementById('pl-step-deg')?.value || 45)));
    const spd = Math.max(0.18, Math.min(0.46, Number(document.getElementById('pl-step-v')?.value || 0.34)));
    const om = Math.max(0.26, Math.min(0.78, Number(document.getElementById('pl-step-w')?.value || 0.55)));
    const payload = { direction, dist_m: dist, deg, speed: spd, omega: om, dry };
    _plSetText('pl-step-feedback', `⏳ 执行 ${direction}${dry ? ' (干跑)' : ''}…`);
    try {
        const r = await fetch('/api/robot/move_step', {
            method: 'POST',
            headers: { 'Content-Type': 'application/json' },
            body: JSON.stringify(payload)
        });
        const d = await r.json();
        _plSetText('pl-step-feedback', (d.ok ? '✓ ' : '⚠ ') + (d.msg || ''));
        if (!d.ok) showToast(d.msg || '单步执行失败', 'error');
        refreshRobotPlanner(false);
    } catch (e) {
        _plSetText('pl-step-feedback', '✗ 单步失败：' + e);
    }
}

function plInitDefaultSteps() {
    if (_plannerSteps.length) return;
    _plannerSteps = [
        { type: 'gait', label: '官方标准步态（速档1+抬脚0.06m）', swing_height: 0.06, speed_mode: 1, balance_mode: 0 },
        { type: 'move', label: '官方稳步前进 1.0m', direction: 'forward', dist_m: 1.0, speed: 0.34 },
        { type: 'wait', label: '停稳 1.2s', sec: 1.2 },
        { type: 'arm_action', label: '挥手打招呼(#25)', action_id: 25 },
        { type: 'wait', label: '停稳 1.2s', sec: 1.2 },
        { type: 'move', label: '稳步后退 0.8m 归位', direction: 'backward', dist_m: 0.8, speed: 0.26 }
    ];
    plRenderSteps();
}

function plRenderSteps() {
    const box = document.getElementById('pl-steps-list');
    if (!box) return;
    if (!_plannerSteps.length) {
        box.innerHTML = '<div class="g1-sub">规划步骤为空：点击上方「载入预设」或「+快捷步骤」编排路线。</div>';
        return;
    }
    box.innerHTML = '';
    _plannerSteps.forEach((s, idx) => {
        const row = document.createElement('div');
        row.className = 'motion-row';
        row.style.cursor = 'default';
        row.innerHTML = `<div class="nm">${idx + 1}. ${s.label || s.type}</div><div class="meta">${s.type}</div>`;
        const act = document.createElement('div');
        act.className = 'act';
        const del = document.createElement('button');
        del.className = 'del';
        del.textContent = '删';
        del.onclick = () => { _plannerSteps.splice(idx, 1); plRenderSteps(); };
        act.appendChild(del);
        row.appendChild(act);
        box.appendChild(row);
    });
}

function plLoadPreset() {
    const pid = document.getElementById('pl-preset-sel')?.value || 'outdoor_light_check';
    const hit = _plannerPresets.find(p => p.id === pid);
    if (hit && Array.isArray(hit.steps)) {
        _plannerSteps = hit.steps.map(x => Object.assign({}, x));
        plRenderSteps();
        _plSetText('pl-plan-msg', `已载入：${hit.name}`);
        return;
    }
    // 离线兜底
    plInitDefaultSteps();
}

function plClearSteps() {
    _plannerSteps = [];
    plRenderSteps();
}

function plAddQuickStep(kind) {
    const map = {
        forward: { type: 'move', label: '稳步前进 0.8m', direction: 'forward', dist_m: 0.8, speed: 0.34 },
        turn_left: { type: 'turn', label: '标准左转 45°', direction: 'left', deg: 45, omega: 0.55 },
        turn_right: { type: 'turn', label: '标准右转 45°', direction: 'right', deg: 45, omega: 0.55 },
        wait: { type: 'wait', label: '停稳 1.5s', sec: 1.5 },
        wave: { type: 'arm_action', label: '挥手打招呼(#25)', action_id: 25 },
        heart: { type: 'arm_action', label: '双手比心(#20)', action_id: 20 },
        dance: { type: 'dance', label: '阳光展翅·双挥手比心', dance_id: 'sway_groove', speed_scale: 0.9 },
        tts: { type: 'tts', label: '语音：你好欢迎参观', text: '你好呀，我是时迁，欢迎来到实测现场！' }
    };
    if (map[kind]) {
        _plannerSteps.push(Object.assign({}, map[kind]));
        plRenderSteps();
    }
}

async function plRunPlan(dry) {
    if (!_plannerSteps.length) {
        showToast('请先添加至少一步规划步骤', 'error');
        return;
    }
    if (!dry && !confirm(`确认在真机上执行当前 ${ _plannerSteps.length } 步户外轻步规划？\n\n请确认：\n① 机器人已在站立/奔跑态 (FSM 200/801/802)\n② 周围 1.5 m 内空旷安全\n③ 随时可点页面右上角「全局急停」停步`)) return;
    _plSetText('pl-plan-msg', dry ? '干跑校验中…' : '启动真机轻步执行…');
    try {
        const r = await fetch('/api/robot/plan/run', {
            method: 'POST',
            headers: { 'Content-Type': 'application/json' },
            body: JSON.stringify({ name: '户外组合规划', steps: _plannerSteps, dry: !!dry, ensure_gait: true })
        });
        const d = await r.json();
        _plSetText('pl-plan-msg', (d.ok ? '✓ ' : '⚠ ') + (d.msg || ''));
        showToast(d.msg || (d.ok ? '规划已启动' : '启动失败'), d.ok ? 'success' : 'error');
        refreshRobotPlanner(false);
    } catch (e) {
        _plSetText('pl-plan-msg', '✗ 启动规划失败：' + e);
    }
}

async function plPlanStop() {
    try {
        const r = await fetch('/api/robot/plan/stop', { method: 'POST', headers: { 'Content-Type': 'application/json' }, body: '{}' });
        const d = await r.json();
        _plSetText('pl-plan-msg', '⏹ ' + (d.msg || '已停步'));
        _plSetText('pl-step-feedback', '⏹ ' + (d.msg || '已停步'));
        refreshRobotPlanner(false);
    } catch (e) {
        _plSetText('pl-plan-msg', '✗ 停止失败：' + e);
    }
}

async function plNavAction(subpath, body) {
    try {
        const r = await fetch('/api/nav/' + subpath, {
            method: 'POST',
            headers: { 'Content-Type': 'application/json' },
            body: JSON.stringify(body || {})
        });
        const d = await r.json();
        _plSetText('pl-nav-feedback', (d.ok ? '✓ ' : '⚠ ') + (d.msg || subpath));
        showToast(d.msg || (d.ok ? '操作成功' : '操作失败'), d.ok ? 'success' : 'error');
        refreshRobotPlanner(false);
    } catch (e) {
        _plSetText('pl-nav-feedback', '✗ 导航台请求失败：' + e);
    }
}

async function plNavStart(dry) {
    if (!dry && !confirm('确认启动「真走避障导航」？（保持当前官方走跑模式稳站，绝不突变模式；请确认场地安全）')) return;
    await plNavAction('start', { dry: !!dry, bringup: false });
}

async function plNavSetProfile() {
    const prof = document.getElementById('pl-patrol-prof')?.value || 'outdoor_test';
    await plNavAction('profile', { profile: prof });
}

async function plNavStartPatrol() {
    await plStartQueuePatrol(false);
}

// ======================================================================
// 2026-12-23 主控台内嵌：实时视觉画面划线引导 + 雷达黑白同步校验 + 断点续跑 + 静音总开关
// ======================================================================
const _plBw = {
    viewMode: 'vision',    // vision(默认：第一视角画面画线) | lidar(雷达俯视画线)
    tool: 'free',          // free | poly | keepout
    showMarkers: true,     // true=精准小点标(不遮通道) | false=纯黑白图
    draft: [],             // [[wx, wy], ...] 世界系投影航点
    draftBody: [],         // [[bx, by], ...] 机体系投影点（供 5012 直接沿视觉线稳步走）
    parsed: [],            // 平滑校验后预览点
    drawing: false,
    drawSource: 'vision',  // vision | lidar
    koStart: null,
    koDrag: null,
    bwImg: new Image(),
    bwLoaded: false,
    camImg: new Image(),
    camLoaded: false,
    camBusy: false,
    nav5020: {},
    det: null,
    queue: [],
    voiceEnabled: false,
    inited: false,
};

// G1 头部相机地面投影参数（1280x720 实测标定：机头高 1.18m，俯角 32°，HFOV 78° / VFOV 48°）
const _PL_CAM = {
    h: 1.18,
    pitchRad: 32.0 * Math.PI / 180,
    tanHalfH: Math.tan(39.0 * Math.PI / 180),
    tanHalfV: Math.tan(24.0 * Math.PI / 180),
    minX: 0.45,
    maxX: 4.60,
};

function _plVisionToBody(cv, cx, cy) {
    const u = Math.max(0.02, Math.min(0.98, cx / cv.width));
    const v = Math.max(0.06, Math.min(0.98, cy / cv.height));
    const alphaV = Math.atan((v - 0.5) * 2.0 * _PL_CAM.tanHalfV);
    const dep = Math.max(12.0 * Math.PI / 180, _PL_CAM.pitchRad + alphaV);
    const bx = Math.max(_PL_CAM.minX, Math.min(_PL_CAM.maxX, _PL_CAM.h / Math.tan(dep)));
    const rayLen = _PL_CAM.h / Math.sin(dep);
    const by = Math.max(-2.6, Math.min(2.6, rayLen * (0.5 - u) * 2.0 * _PL_CAM.tanHalfH * Math.cos(alphaV)));
    return [Number(bx.toFixed(3)), Number(by.toFixed(3))];
}

function _plBodyToVision(cv, bx, by) {
    if (bx < 0.35 || bx > 8.0) return null;
    const dep = Math.atan2(_PL_CAM.h, bx);
    const alphaV = dep - _PL_CAM.pitchRad;
    const v = 0.5 + Math.tan(alphaV) / (2.0 * _PL_CAM.tanHalfV);
    const rayLen = Math.hypot(bx, _PL_CAM.h);
    const denom = Math.max(0.15, rayLen * 2.0 * _PL_CAM.tanHalfH * Math.cos(alphaV));
    const u = 0.5 - (by / denom);
    if (u < -0.15 || u > 1.15 || v < -0.15 || v > 1.15) return null;
    return [u * cv.width, v * cv.height];
}

function _plBodyToWorld(bx, by) {
    const [rx, ry, yaw] = _plRobotPose();
    const c = Math.cos(yaw), s = Math.sin(yaw);
    return [Number((rx + bx * c - by * s).toFixed(3)), Number((ry + bx * s + by * c).toFixed(3))];
}

function _plWorldToBody(wx, wy) {
    const [rx, ry, yaw] = _plRobotPose();
    const dx = wx - rx, dy = wy - ry;
    const c = Math.cos(-yaw), s = Math.sin(-yaw);
    return [dx * c - dy * s, dx * s + dy * c];
}

function plSetCanvasView(mode) {
    _plBw.viewMode = (mode === 'lidar') ? 'lidar' : 'vision';
    const bV = document.getElementById('pl-view-vision');
    const bL = document.getElementById('pl-view-lidar');
    if (bV) bV.className = 'g1-btn ' + (_plBw.viewMode === 'vision' ? 'primary' : 'ghost');
    if (bL) bL.className = 'g1-btn ' + (_plBw.viewMode === 'lidar' ? 'primary' : 'ghost');
    const vw = document.getElementById('pl-vision-wrap');
    const lw = document.getElementById('pl-lidar-wrap');
    if (vw && lw) {
        if (_plBw.viewMode === 'vision') {
            vw.style.display = 'block';
            lw.style.aspectRatio = '16/9';
            lw.style.maxHeight = '220px';
        } else {
            vw.style.display = 'none';
            lw.style.aspectRatio = '1/1';
            lw.style.maxHeight = '480px';
        }
    }
    plDrawVisionCanvas();
    plDrawBwCanvas();
}

function plToggleMarkers() {
    _plBw.showMarkers = !_plBw.showMarkers;
    const btn = document.getElementById('pl-marker-btn');
    if (btn) {
        btn.textContent = _plBw.showMarkers ? '🎯 精准点标' : '⬜ 纯黑白图';
        btn.className = 'g1-btn ' + (_plBw.showMarkers ? 'ghost' : 'primary');
    }
    plDrawBwCanvas();
}

function _plViewM() { return 12.0; } // 聚焦机器人周围 12m×12m（与 8770 黑白图对齐）

function _plRobotPose() {
    const nav = (_plBw.nav5020 && _plBw.nav5020.nav) ? _plBw.nav5020.nav : {};
    const p = Array.isArray(nav.pose) ? nav.pose : [0, 0, 0];
    return [Number(p[0] || 0), Number(p[1] || 0), Number(p[2] || 0) * Math.PI / 180];
}

// 黑白底图与实时探测点是机体系（中心=机器人，右=+X正前，上=+Y左）
// 画线/路线是世界系，必须经过机器人当前 pose 双向转换，否则机身转头 180° 时画线会跑反
function _plBodyToCanvas(cv, bx, by) {
    const sc = cv.width / _plViewM();
    return [cv.width / 2 + bx * sc, cv.height / 2 - by * sc];
}

function _plCanvasToWorld(cv, cx, cy) {
    const half = _plViewM() / 2.0;
    const bx = Math.max(-half, Math.min(half, ((cx / cv.width) - 0.5) * _plViewM()));
    const by = Math.max(-half, Math.min(half, (0.5 - (cy / cv.height)) * _plViewM()));
    return _plBodyToWorld(bx, by);
}

function _plWorldToCanvas(cv, wx, wy) {
    const [bx, by] = _plWorldToBody(wx, wy);
    return _plBodyToCanvas(cv, bx, by);
}

function _plEvPos(cv, e) {
    const r = cv.getBoundingClientRect();
    return [(e.clientX - r.left) * (cv.width / r.width), (e.clientY - r.top) * (cv.height / r.height)];
}

function plSetDrawTool(t) {
    _plBw.tool = t;
    ['free', 'poly', 'ko'].forEach((k) => {
        const el = document.getElementById('pl-tool-' + k);
        if (!el) return;
        const on = (k === t) || (k === 'ko' && t === 'keepout');
        el.className = 'g1-btn ' + (on ? 'primary' : 'ghost');
    });
    const tips = {
        free: '📷 自由画线：在视觉画面地面上按住左键拖出路径，松手自动转 3D 航点并同步雷达校验',
        poly: '📍 逐点连线：在视觉画面地面依次左键点击设置航点，机器人自主沿线寻路',
        keepout: '🚫 划禁行区：请切换到「📡 雷达俯视划线」框选矩形禁行区',
    };
    _plSetText('pl-vision-tip', tips[t] || '');
    _plSetText('pl-canvas-tip', tips[t] || '');
}

function plClearDraft() {
    _plBw.draft = [];
    _plBw.draftBody = [];
    _plBw.parsed = [];
    _plSetText('pl-nav-feedback', '已清除视觉画线草稿（机器人保持当前稳站，不原地踏步）');
    plDrawVisionCanvas();
    plDrawBwCanvas();
}

async function _plPreviewDraft() {
    if (_plBw.draft.length < 2) { _plBw.parsed = []; return; }
    try {
        const r = await fetch('/api/nav/routes/parse', {
            method: 'POST', headers: { 'Content-Type': 'application/json' },
            body: JSON.stringify({ points: _plBw.draft })
        });
        const d = await r.json();
        if (d.ok && d.waypoints) {
            _plBw.parsed = d.waypoints;
            _plSetText('pl-nav-feedback', `✓ 视觉虚拟线校验通过：${d.wp_count} 航点，总长 ${d.length_m} m（可点「沿视觉线自主寻路真走」或「稳步直走」）`);
        } else if (d.errors) {
            _plBw.parsed = [];
            _plSetText('pl-nav-feedback', '⚠ 雷达地图提示：' + d.errors.join('；') + '（若前方画面实测空旷，可点「沿视觉线稳步直走(5012)」）');
        }
    } catch (e) {}
    plDrawVisionCanvas();
    plDrawBwCanvas();
}

function _plInitBwCanvasOnce() {
    if (_plBw.inited) return;
    const cv = document.getElementById('pl-bw-canvas');
    const vcv = document.getElementById('pl-vision-canvas');
    if (!cv && !vcv) return;
    _plBw.inited = true;

    // 1) 实时视觉画布鼠标划线（自动地面投影为机体系+世界系航点，并从脚下原点起连）
    if (vcv) {
        vcv.addEventListener('mousedown', (e) => {
            if (e.button !== 0) return;
            if (_plBw.tool === 'keepout') {
                showToast('禁行区框选请在「📡 雷达俯视划线」视图操作', 'info');
                return;
            }
            const [cx, cy] = _plEvPos(vcv, e);
            const bp = _plVisionToBody(vcv, cx, cy);
            const wp = _plBodyToWorld(bp[0], bp[1]);
            const originW = _plBodyToWorld(0.0, 0.0);
            _plBw.drawSource = 'vision';
            if (_plBw.tool === 'free') {
                _plBw.drawing = true;
                _plBw.draftBody = [[0.0, 0.0], bp];
                _plBw.draft = [originW, wp];
                _plBw.parsed = [];
                plDrawVisionCanvas();
                plDrawBwCanvas();
            } else if (_plBw.tool === 'poly') {
                if (!_plBw.draft.length) {
                    _plBw.draftBody = [[0.0, 0.0]];
                    _plBw.draft = [originW];
                }
                _plBw.draftBody.push(bp);
                _plBw.draft.push(wp);
                _plPreviewDraft();
                plDrawVisionCanvas();
                plDrawBwCanvas();
            }
        });
        vcv.addEventListener('mousemove', (e) => {
            if (!(_plBw.drawing && _plBw.drawSource === 'vision' && _plBw.tool === 'free')) return;
            const [cx, cy] = _plEvPos(vcv, e);
            const bp = _plVisionToBody(vcv, cx, cy);
            const lastB = _plBw.draftBody[_plBw.draftBody.length - 1];
            if (!lastB || Math.hypot(bp[0] - lastB[0], bp[1] - lastB[1]) >= 0.10) {
                _plBw.draftBody.push(bp);
                _plBw.draft.push(_plBodyToWorld(bp[0], bp[1]));
                plDrawVisionCanvas();
                plDrawBwCanvas();
            }
        });
    }

    // 2) 激光雷达俯视画布鼠标划线/框选禁行区
    if (cv) {
        cv.addEventListener('mousedown', (e) => {
            if (e.button !== 0) return;
            const [cx, cy] = _plEvPos(cv, e);
            const wp = _plCanvasToWorld(cv, cx, cy);
            const bp = _plWorldToBody(wp[0], wp[1]);
            _plBw.drawSource = 'lidar';
            if (_plBw.tool === 'free') {
                _plBw.drawing = true;
                _plBw.draft = [wp];
                _plBw.draftBody = [bp];
                _plBw.parsed = [];
                plDrawVisionCanvas();
                plDrawBwCanvas();
            } else if (_plBw.tool === 'poly') {
                _plBw.draft.push(wp);
                _plBw.draftBody.push(bp);
                _plPreviewDraft();
                plDrawVisionCanvas();
                plDrawBwCanvas();
            } else if (_plBw.tool === 'keepout') {
                _plBw.koStart = wp;
                _plBw.koDrag = wp;
                plDrawBwCanvas();
            }
        });
        cv.addEventListener('mousemove', (e) => {
            const [cx, cy] = _plEvPos(cv, e);
            const wp = _plCanvasToWorld(cv, cx, cy);
            if (_plBw.drawing && _plBw.drawSource === 'lidar' && _plBw.tool === 'free') {
                const last = _plBw.draft[_plBw.draft.length - 1];
                if (!last || Math.hypot(wp[0] - last[0], wp[1] - last[1]) >= 0.08) {
                    _plBw.draft.push(wp);
                    _plBw.draftBody.push(_plWorldToBody(wp[0], wp[1]));
                    plDrawVisionCanvas();
                    plDrawBwCanvas();
                }
            } else if (_plBw.koStart && _plBw.tool === 'keepout') {
                _plBw.koDrag = wp;
                plDrawBwCanvas();
            }
        });
    }

    window.addEventListener('mouseup', async () => {
        if (_plBw.drawing && _plBw.tool === 'free') {
            _plBw.drawing = false;
            await _plPreviewDraft();
        }
        if (_plBw.koStart && _plBw.koDrag && _plBw.tool === 'keepout') {
            const a = _plBw.koStart, b = _plBw.koDrag;
            _plBw.koStart = null; _plBw.koDrag = null;
            if (Math.hypot(b[0] - a[0], b[1] - a[1]) >= 0.15) {
                await plNavAction('keepout', {
                    action: 'add', type: 'rect',
                    x0: a[0], y0: a[1], x1: b[0], y1: b[1],
                    name: '禁行区_' + ((_plBw.nav5020.keepouts || []).length + 1),
                });
            }
            plDrawBwCanvas();
        }
    });

    // 持续拉取实时摄像头画面（~3.3Hz）+ 黑白雷达探测图（~1.25Hz，降低 5011/8770 并发压力）
    setInterval(plPollVisionCam, 300);
    setInterval(plPollBwLidar, 800);
    plPollVisionCam();
    plPollBwLidar();
}

function plPollVisionCam() {
    const sec = document.getElementById('tab-planner');
    if (!sec || sec.classList.contains('hidden')) return;
    if (_plBw.viewMode !== 'vision' || _plBw.camBusy) return;
    _plBw.camBusy = true;
    const img = new Image();
    img.onload = () => {
        _plBw.camImg = img;
        _plBw.camLoaded = true;
        _plBw.camBusy = false;
        plDrawVisionCanvas();
    };
    img.onerror = () => {
        // 兜底尝试 5020 视觉桥截图
        const fb = new Image();
        fb.onload = () => { _plBw.camImg = fb; _plBw.camLoaded = true; _plBw.camBusy = false; plDrawVisionCanvas(); };
        fb.onerror = () => { _plBw.camBusy = false; plDrawVisionCanvas(); };
        fb.src = '/api/nav/vision.jpg?t=' + Date.now();
    };
    img.src = '/api/sensors/video.jpg?t=' + Date.now();
}

function plDrawVisionCanvas() {
    const cv = document.getElementById('pl-vision-canvas');
    if (!cv) return;
    const ctx = cv.getContext('2d');
    const w = cv.width, h = cv.height;

    // 1) 实时摄像头底图
    ctx.fillStyle = '#0f172a';
    ctx.fillRect(0, 0, w, h);
    if (_plBw.camLoaded && _plBw.camImg.naturalWidth > 0) {
        ctx.drawImage(_plBw.camImg, 0, 0, w, h);
    } else {
        ctx.fillStyle = '#94a3b8';
        ctx.font = '14px sans-serif';
        ctx.textAlign = 'center';
        ctx.fillText('正在接入机器人头部实时视觉画面…', w / 2, h / 2);
        ctx.textAlign = 'left';
    }

    // 2) 地面透视距离标尺（1m / 2m / 3m / 4m + 机身通行宽度 ±0.30m 引导线）
    ctx.save();
    ctx.strokeStyle = 'rgba(255,255,255,0.28)';
    ctx.lineWidth = 1;
    ctx.setLineDash([4, 4]);
    for (const d of [1.0, 2.0, 3.0, 4.0]) {
        const pL = _plBodyToVision(cv, d, 0.85);
        const pR = _plBodyToVision(cv, d, -0.85);
        if (pL && pR) {
            ctx.beginPath(); ctx.moveTo(pL[0], pL[1]); ctx.lineTo(pR[0], pR[1]); ctx.stroke();
            ctx.fillStyle = 'rgba(15,23,42,0.65)';
            ctx.fillRect(pR[0] - 32, pR[1] - 12, 32, 14);
            ctx.fillStyle = '#e2e8f0';
            ctx.font = 'bold 10px sans-serif';
            ctx.fillText(d.toFixed(0) + 'm', pR[0] - 26, pR[1] - 2);
        }
    }
    // 机身通道左右边线（±0.28m）
    ctx.strokeStyle = 'rgba(56,189,248,0.45)';
    for (const yOff of [-0.28, 0.28]) {
        const p0 = _plBodyToVision(cv, 0.85, yOff);
        const p1 = _plBodyToVision(cv, 4.0, yOff);
        if (p0 && p1) {
            ctx.beginPath(); ctx.moveTo(p0[0], p0[1]); ctx.lineTo(p1[0], p1[1]); ctx.stroke();
        }
    }
    ctx.restore();

    // 3) 机器人自主寻路/动态绕障路径（5020 nav.path 反投影回视觉画面：绿色/橙色）
    const nav = (_plBw.nav5020 && _plBw.nav5020.nav) ? _plBw.nav5020.nav : {};
    if (Array.isArray(nav.path) && nav.path.length >= 2) {
        ctx.save();
        ctx.strokeStyle = nav.detour_active ? '#f59e0b' : '#22c55e';
        ctx.lineWidth = 4;
        ctx.setLineDash([8, 4]);
        ctx.beginPath();
        let started = false;
        for (const wp of nav.path) {
            const [bx, by] = _plWorldToBody(wp[0], wp[1]);
            const vp = _plBodyToVision(cv, bx, by);
            if (!vp) continue;
            if (!started) { ctx.moveTo(vp[0], vp[1]); started = true; } else ctx.lineTo(vp[0], vp[1]);
        }
        if (started) ctx.stroke();
        ctx.restore();
    }

    // 4) 用户在视觉画面上画出的虚拟线（发光青色 + 航点距离标注）
    const dpts = _plBw.parsed.length >= 2 ? _plBw.parsed : _plBw.draft;
    if (dpts.length >= 1) {
        const vpts = [];
        let totLen = 0.0;
        for (let i = 0; i < dpts.length; i++) {
            if (i > 0) totLen += Math.hypot(dpts[i][0] - dpts[i - 1][0], dpts[i][1] - dpts[i - 1][1]);
            const [bx, by] = _plWorldToBody(dpts[i][0], dpts[i][1]);
            const vp = _plBodyToVision(cv, Math.max(0.72, bx), by);
            if (vp) vpts.push({ x: vp[0], y: vp[1], bx, by, dist: totLen, idx: i });
        }
        if (vpts.length >= 2) {
            ctx.save();
            ctx.strokeStyle = 'rgba(6,182,212,0.35)';
            ctx.lineWidth = 10;
            ctx.lineCap = 'round';
            ctx.lineJoin = 'round';
            ctx.beginPath();
            vpts.forEach((p, i) => { if (i === 0) ctx.moveTo(p.x, p.y); else ctx.lineTo(p.x, p.y); });
            ctx.stroke();

            ctx.strokeStyle = '#22d3ee';
            ctx.lineWidth = 3.5;
            ctx.beginPath();
            vpts.forEach((p, i) => { if (i === 0) ctx.moveTo(p.x, p.y); else ctx.lineTo(p.x, p.y); });
            ctx.stroke();

            vpts.forEach((p, i) => {
                ctx.fillStyle = (i === vpts.length - 1) ? '#ef4444' : (i === 0 ? '#22c55e' : '#06b6d4');
                ctx.strokeStyle = '#ffffff';
                ctx.lineWidth = 1.5;
                ctx.beginPath(); ctx.arc(p.x, p.y, i === vpts.length - 1 ? 6 : 4, 0, Math.PI * 2);
                ctx.fill(); ctx.stroke();
            });
            const endP = vpts[vpts.length - 1];
            const tag = `视觉目标 ${totLen.toFixed(2)}m (${endP.bx.toFixed(1)}, ${endP.by >= 0 ? '+' : ''}${endP.by.toFixed(1)})`;
            ctx.font = 'bold 11px sans-serif';
            const tw = ctx.measureText(tag).width + 10;
            const tx = Math.max(6, Math.min(w - tw - 6, endP.x - tw / 2));
            const ty = Math.max(20, endP.y - 12);
            ctx.fillStyle = 'rgba(15,23,42,0.85)';
            ctx.fillRect(tx, ty - 14, tw, 18);
            ctx.fillStyle = '#38bdf8';
            ctx.fillText(tag, tx + 5, ty - 1);
            ctx.restore();
        }
    }

    // 5) 近距雷达障碍警示徽标（在视觉画面右上角实时提示最近障碍物距离）
    const det = _plBw.det;
    if (det && det.objects && det.objects.length) {
        const near = det.objects[0];
        const col = near.threat === 'STOP' ? '#dc2626' : (near.threat === 'CAUTION' ? '#d97706' : '#0f766e');
        const txt = `雷达最近: ${near.category_cn} ${Number(near.dist_m).toFixed(2)}m [${near.dir}]`;
        ctx.save();
        ctx.font = 'bold 11px sans-serif';
        const tw = ctx.measureText(txt).width + 14;
        ctx.fillStyle = 'rgba(15,23,42,0.82)';
        ctx.fillRect(w - tw - 8, 8, tw, 22);
        ctx.strokeStyle = col;
        ctx.lineWidth = 1.5;
        ctx.strokeRect(w - tw - 8, 8, tw, 22);
        ctx.fillStyle = '#f8fafc';
        ctx.fillText(txt, w - tw - 1, 23);
        ctx.restore();
    }
}

async function plWalkVisualDirect(dry) {
    // 把视觉画出的折线（机体系坐标）转换为 5012 官方稳步闭环段（原地IMU转向 + IMU保向直行 + 0.45m雷达停障）
    let bpts = (_plBw.draftBody && _plBw.draftBody.length >= 2) ? _plBw.draftBody : [];
    if (bpts.length < 2) {
        const wpts = _plBw.parsed.length >= 2 ? _plBw.parsed : _plBw.draft;
        if (wpts.length < 2) { showToast('请先在视觉画面上用鼠标画一条虚拟线', 'error'); return; }
        bpts = wpts.map((p) => _plWorldToBody(p[0], p[1]));
    }
    // 抽稀成简洁拐点（段长 ≥ 0.35m）
    const simp = [bpts[0]];
    for (let i = 1; i < bpts.length; i++) {
        const prev = simp[simp.length - 1];
        if (Math.hypot(bpts[i][0] - prev[0], bpts[i][1] - prev[1]) >= 0.35 || i === bpts.length - 1) {
            simp.push(bpts[i]);
        }
    }
    const steps = [];
    let curHeading = 0.0;
    let totalDist = 0.0;
    for (let i = 1; i < simp.length; i++) {
        const dx = simp[i][0] - simp[i - 1][0];
        const dy = simp[i][1] - simp[i - 1][1];
        const segD = Math.hypot(dx, dy);
        if (segD < 0.15) continue;
        const tgtH = Math.atan2(dy, dx);
        let dAng = tgtH - curHeading;
        while (dAng > Math.PI) dAng -= 2 * Math.PI;
        while (dAng < -Math.PI) dAng += 2 * Math.PI;
        const deg = Math.round(Math.abs(dAng) * 180 / Math.PI);
        if (deg >= 8) {
            steps.push({
                type: 'turn',
                label: `视觉转向 ${dAng > 0 ? '左' : '右'} ${deg}°`,
                direction: dAng > 0 ? 'left' : 'right',
                deg: Math.min(180, deg),
                omega: 0.60,
            });
            steps.push({ type: 'wait', label: '停稳 0.8s', sec: 0.8 });
        }
        const walkD = Number(Math.min(3.8, segD).toFixed(2));
        steps.push({
            type: 'move',
            label: `沿视觉线稳步前进 ${walkD}m`,
            direction: 'forward',
            dist_m: walkD,
            speed: 0.34,
        });
        steps.push({ type: 'wait', label: '停稳 0.8s', sec: 0.8 });
        curHeading = tgtH;
        totalDist += walkD;
    }
    if (!steps.length) { showToast('画线太短（需 ≥ 0.2m），请重新在地面画线', 'error'); return; }
    if (!dry && !confirm(`确认让机器人沿视觉画线稳步直走（共 ${totalDist.toFixed(2)}m，${steps.length} 步）？\n\n启用：官方标准 1.2× 步态 + 200Hz IMU 航向保持 + 激光雷达 0.45m 遇障自动停步`)) return;
    _plSetText('pl-nav-feedback', `⏳ 已下发视觉画线直走（总长 ${totalDist.toFixed(2)}m）…`);
    try {
        const r = await fetch('/api/robot/plan/run', {
            method: 'POST', headers: { 'Content-Type': 'application/json' },
            body: JSON.stringify({ name: `视觉画线稳步走(${totalDist.toFixed(1)}m)`, steps, dry: !!dry, ensure_gait: true })
        });
        const d = await r.json();
        _plSetText('pl-nav-feedback', (d.ok ? '✓ ' : '⚠ ') + (d.msg || ''));
        showToast(d.msg || (d.ok ? '已开始沿视觉线行走' : '下发失败'), d.ok ? 'success' : 'error');
        refreshRobotPlanner(false);
    } catch (e) {
        _plSetText('pl-nav-feedback', '✗ 视觉直走失败：' + e);
    }
}

async function plPollBwLidar() {
    const sec = document.getElementById('tab-planner');
    if (!sec || sec.classList.contains('hidden')) return;
    try {
        const r = await fetch('/api/lidar/detections', { cache: 'no-store' });
        if (r.ok) {
            const det = await r.json();
            _plBw.det = det;
            _plRenderDetections(det);
        }
    } catch (e) {}
    const img = new Image();
    img.onload = () => { _plBw.bwImg = img; _plBw.bwLoaded = true; plDrawBwCanvas(); };
    img.src = '/api/lidar/map_bw.png?t=' + Date.now();
}

function _plRenderDetections(det) {
    if (!det) return;
    const vd = document.getElementById('pl-detect-verdict');
    if (vd) {
        vd.style.background = '#1e293b';
        vd.style.color = '#f8fafc';
        vd.style.border = '1px solid #334155';
        const icon = det.robot_can_see ? (det.stop_count > 0 ? '⛔ ' : '✅ ') : '⚠ ';
        vd.textContent = icon + (det.verdict || '等待点云') +
            `（原始 ${det.raw_points || 0} 点 / 障碍 ${det.obstacle_points || 0} 点 / ${det.detected_count || 0} 目标）`;
    }
    const dl = document.getElementById('pl-detect-list');
    if (dl) {
        const objs = det.objects || [];
        if (!objs.length) {
            dl.innerHTML = '<span class="text-slate-400">量程内未检测到明显障碍物聚类</span>';
        } else {
            dl.innerHTML = objs.slice(0, 8).map((o) => {
                const col = o.threat === 'STOP' ? '#dc2626' : (o.threat === 'CAUTION' ? '#d97706' : '#2563eb');
                const nxy = Array.isArray(o.near_xy) ? o.near_xy : [o.cx || 0, o.cy || 0];
                return `<div style="display:flex;justify-content:space-between;padding:2px 0;border-bottom:1px solid #e2e8f0">
                    <span style="color:${col};font-weight:600">#${o.id} ${o.category_cn} [${o.dir} ${o.angle_deg > 0 ? '+' : ''}${o.angle_deg}°]</span>
                    <span style="font-variant-numeric:tabular-nums">距 <b>${Number(o.dist_m).toFixed(2)}m</b> · 点(${Number(nxy[0]).toFixed(2)}, ${Number(nxy[1]).toFixed(2)}) · ${Math.round((o.confidence || 0) * 100)}%</span>
                </div>`;
            }).join('');
        }
    }
}

function plDrawBwCanvas() {
    const cv = document.getElementById('pl-bw-canvas');
    if (!cv) return;
    const ctx = cv.getContext('2d');
    const w = cv.width, h = cv.height;
    const sc = w / _plViewM();
    const cx = w / 2, cy = h / 2;

    // 1) 黑白底图（浅灰=未知，白=可走，黑=障碍）
    ctx.fillStyle = '#c8ccd2';
    ctx.fillRect(0, 0, w, h);
    if (_plBw.bwLoaded && _plBw.bwImg.naturalWidth > 0) {
        // 8770 地图 24m×24m，居中裁切 12m×12m 以放大细节
        const iw = _plBw.bwImg.naturalWidth, ih = _plBw.bwImg.naturalHeight;
        ctx.imageSmoothingEnabled = false;
        if (iw >= 400 && ih >= 400) {
            ctx.drawImage(_plBw.bwImg, iw * 0.25, ih * 0.25, iw * 0.5, ih * 0.5, 0, 0, w, h);
        } else {
            ctx.drawImage(_plBw.bwImg, 0, 0, w, h);
        }
    }

    // 2) 1m 参考网格 + 坐标轴（机体系：右=正前 +X，上=左侧 +Y）
    ctx.strokeStyle = 'rgba(15,23,42,0.12)';
    ctx.lineWidth = 1;
    for (let m = -6; m <= 6; m++) {
        const [gx, gy] = _plBodyToCanvas(cv, m, m);
        ctx.beginPath(); ctx.moveTo(gx, 0); ctx.lineTo(gx, h); ctx.stroke();
        ctx.beginPath(); ctx.moveTo(0, gy); ctx.lineTo(w, gy); ctx.stroke();
    }

    // 3) 停障圈 0.55m（红）+ 警戒圈 1.20m（橙）
    ctx.save();
    ctx.setLineDash([5, 4]);
    ctx.strokeStyle = 'rgba(220,38,38,0.85)';
    ctx.lineWidth = 1.6;
    ctx.beginPath(); ctx.arc(cx, cy, 0.55 * sc, 0, Math.PI * 2); ctx.stroke();
    ctx.strokeStyle = 'rgba(217,119,6,0.65)';
    ctx.lineWidth = 1.2;
    ctx.beginPath(); ctx.arc(cx, cy, 1.20 * sc, 0, Math.PI * 2); ctx.stroke();
    ctx.restore();

    // 4) 精准小位置障碍标注（实时探测点是机体系，直接贴合黑白底图）
    const det = _plBw.det;
    if (_plBw.showMarkers && det && det.objects) {
        const placedTags = [];
        for (const obj of det.objects) {
            const nxy = Array.isArray(obj.near_xy) ? obj.near_xy : [obj.cx || 0, obj.cy || 0];
            const [nx, ny] = _plBodyToCanvas(cv, nxy[0], nxy[1]);
            const col = obj.threat === 'STOP' ? '#dc2626' : (obj.threat === 'CAUTION' ? '#ea580c' : '#2563eb');
            const isWall = !!obj.is_wall || obj.category === 'wall_or_large';
            ctx.save();

            // 仅对紧凑独立小障碍（≤0.9m）画紧贴实体的细小外框；墙体/大边界不画大框，只标最近精准点
            if (!isWall && Array.isArray(obj.bbox)) {
                const [bx0, by0, bx1, by1] = obj.bbox;
                const [px0, py0] = _plBodyToCanvas(cv, bx0, by1);
                const [px1, py1] = _plBodyToCanvas(cv, bx1, by0);
                const rw = Math.max(6, px1 - px0), rh = Math.max(6, py1 - py0);
                if (rw <= 48 && rh <= 48) {
                    ctx.strokeStyle = col;
                    ctx.lineWidth = obj.threat === 'STOP' ? 1.8 : 1.2;
                    ctx.strokeRect(px0, py0, rw, rh);
                }
            }

            // 在真实最近障碍点打一枚精准小红/橙/蓝圆点
            const dotR = obj.threat === 'STOP' ? 4.5 : (obj.threat === 'CAUTION' ? 3.8 : 3.0);
            ctx.beginPath();
            ctx.arc(nx, ny, dotR + 1.4, 0, Math.PI * 2);
            ctx.fillStyle = '#ffffff';
            ctx.fill();
            ctx.beginPath();
            ctx.arc(nx, ny, dotR, 0, Math.PI * 2);
            ctx.fillStyle = col;
            ctx.fill();

            // 极简短标签：仅标近距关键目标（≤2.6m 或前 6 个），自动避让不互相重叠
            const showTag = (obj.threat === 'STOP' || obj.threat === 'CAUTION' || obj.id <= 6);
            if (showTag) {
                const tag = `#${obj.id} ${Number(obj.dist_m).toFixed(2)}m`;
                ctx.font = 'bold 10px sans-serif';
                const tw = ctx.measureText(tag).width + 6;
                const th = 13;
                let tx = nx + 6, ty = ny - 6;
                if (tx + tw > w - 4) tx = nx - tw - 6;
                if (ty < th + 2) ty = ny + th + 4;
                const clash = placedTags.some((p) =>
                    Math.abs(p[0] - tx) < (tw + p[2]) * 0.48 && Math.abs(p[1] - ty) < 13
                );
                if (!clash) {
                    placedTags.push([tx, ty, tw]);
                    ctx.fillStyle = 'rgba(255,255,255,0.90)';
                    ctx.fillRect(tx, ty - th + 2, tw, th);
                    ctx.strokeStyle = col;
                    ctx.lineWidth = 0.8;
                    ctx.strokeRect(tx, ty - th + 2, tw, th);
                    ctx.fillStyle = col;
                    ctx.fillText(tag, tx + 3, ty - 1);
                }
            }
            ctx.restore();
        }
    }

    // 5) 禁行区
    const nav5020 = _plBw.nav5020 || {};
    for (const z of (nav5020.keepouts || [])) {
        if (z.type !== 'rect') continue;
        const [x0, y0] = _plWorldToCanvas(cv, z.x0, z.y0);
        const [x1, y1] = _plWorldToCanvas(cv, z.x1, z.y1);
        ctx.fillStyle = 'rgba(239,68,68,0.28)';
        ctx.strokeStyle = '#dc2626';
        ctx.lineWidth = 1.6;
        ctx.fillRect(Math.min(x0, x1), Math.min(y0, y1), Math.abs(x1 - x0), Math.abs(y1 - y0));
        ctx.strokeRect(Math.min(x0, x1), Math.min(y0, y1), Math.abs(x1 - x0), Math.abs(y1 - y0));
    }
    if (_plBw.koStart && _plBw.koDrag) {
        const [x0, y0] = _plWorldToCanvas(cv, _plBw.koStart[0], _plBw.koStart[1]);
        const [x1, y1] = _plWorldToCanvas(cv, _plBw.koDrag[0], _plBw.koDrag[1]);
        ctx.strokeStyle = '#ef4444';
        ctx.setLineDash([4, 3]);
        ctx.strokeRect(Math.min(x0, x1), Math.min(y0, y1), Math.abs(x1 - x0), Math.abs(y1 - y0));
        ctx.setLineDash([]);
    }

    // 6) 已存路线（1→6）
    const colors = ['#16a34a', '#0284c7', '#7c3aed', '#db2777', '#ca8a04', '#ea580c'];
    (nav5020.routes || []).forEach((rt, idx) => {
        const wps = rt.waypoints || [];
        if (wps.length < 2) return;
        const col = colors[idx % colors.length];
        ctx.save();
        ctx.strokeStyle = col;
        ctx.lineWidth = _plBw.queue.includes(rt.id) ? 3 : 1.6;
        ctx.beginPath();
        wps.forEach((p, i) => {
            const [px, py] = _plWorldToCanvas(cv, p[0], p[1]);
            if (i === 0) ctx.moveTo(px, py); else ctx.lineTo(px, py);
        });
        ctx.stroke();
        const [sx, sy] = _plWorldToCanvas(cv, wps[0][0], wps[0][1]);
        ctx.fillStyle = col;
        ctx.font = 'bold 11px sans-serif';
        ctx.fillText(rt.name || rt.id, sx + 4, sy - 4);
        ctx.restore();
    });

    // 7) 实时动态绕障/执行路径
    const nav = nav5020.nav || {};
    if (Array.isArray(nav.path) && nav.path.length >= 2) {
        ctx.save();
        ctx.strokeStyle = nav.detour_active ? '#f59e0b' : '#16a34a';
        ctx.lineWidth = 3;
        ctx.setLineDash([6, 3]);
        ctx.beginPath();
        nav.path.forEach((p, i) => {
            const [px, py] = _plWorldToCanvas(cv, p[0], p[1]);
            if (i === 0) ctx.moveTo(px, py); else ctx.lineTo(px, py);
        });
        ctx.stroke();
        ctx.restore();
    }

    // 8) 鼠标画线草稿（青色）
    const dpts = _plBw.parsed.length >= 2 ? _plBw.parsed : _plBw.draft;
    if (dpts.length >= 1) {
        ctx.save();
        ctx.strokeStyle = '#0891b2';
        ctx.lineWidth = 3;
        ctx.beginPath();
        dpts.forEach((p, i) => {
            const [px, py] = _plWorldToCanvas(cv, p[0], p[1]);
            if (i === 0) ctx.moveTo(px, py); else ctx.lineTo(px, py);
        });
        ctx.stroke();
        dpts.forEach((p, i) => {
            const [px, py] = _plWorldToCanvas(cv, p[0], p[1]);
            ctx.fillStyle = i === 0 ? '#16a34a' : (i === dpts.length - 1 ? '#dc2626' : '#06b6d4');
            ctx.beginPath(); ctx.arc(px, py, 4, 0, Math.PI * 2); ctx.fill();
        });
        ctx.restore();
    }

    // 9) 机器人中心朝向箭头（黑白图为机体系，机器人恒居中心朝右 +X 正前方）
    ctx.save();
    ctx.translate(cx, cy);
    ctx.fillStyle = '#2563eb';
    ctx.strokeStyle = '#ffffff';
    ctx.lineWidth = 2;
    ctx.beginPath();
    ctx.moveTo(12, 0); ctx.lineTo(-7, -6); ctx.lineTo(-4, 0); ctx.lineTo(-7, 6);
    ctx.closePath();
    ctx.fill(); ctx.stroke();
    ctx.restore();
}

function plUpdatePatrolConsole(nav5020, det) {
    _plInitBwCanvasOnce();
    _plBw.nav5020 = nav5020 || {};
    if (det) { _plBw.det = det; _plRenderDetections(det); }
    const voice = (nav5020 && nav5020.voice) ? nav5020.voice : { voice_enabled: false };
    _plBw.voiceEnabled = !!voice.voice_enabled;
    const vb = document.getElementById('pl-voice-btn');
    if (vb) {
        vb.textContent = _plBw.voiceEnabled
            ? '🔊 语音：已开启'
            : `🔇 语音：已静音（默认·已拦${voice.n_suppressed || 0}）`;
        vb.className = 'g1-btn ' + (_plBw.voiceEnabled ? 'primary' : 'ghost');
    }
    const patrol = (nav5020 && nav5020.patrol) ? nav5020.patrol : {};
    const ck = patrol.checkpoint;
    const ckEl = document.getElementById('pl-ckpt-bar');
    if (ckEl) {
        if (patrol.has_checkpoint && ck) {
            ckEl.textContent = `断点可续跑：[${(ck.queue || []).join(' → ')}] 第 ${(ck.route_idx || 0) + 1} 段 航点 #${(ck.wp_idx || 0) + 1}（${ck.reason || ck.status}）`;
        } else {
            ckEl.textContent = '断点状态：无未完成断点';
        }
    }
    _plRenderRouteList((nav5020 && nav5020.routes) || []);
    plDrawVisionCanvas();
    plDrawBwCanvas();
}

function _plRenderRouteList(routes) {
    const box = document.getElementById('pl-route-list');
    if (!box) return;
    if (!routes.length) {
        box.innerHTML = '<div class="g1-sub">暂无已存路线：请在左侧黑白图上用滑鼠画线并点「💾 存为路线」。</div>';
        return;
    }
    const byId = {};
    routes.forEach((r) => { byId[r.id] = r; });
    _plBw.queue = _plBw.queue.filter((id) => Boolean(byId[id]));
    const ordered = [..._plBw.queue.map((id) => byId[id]), ...routes.filter((r) => !_plBw.queue.includes(r.id))];
    box.innerHTML = ordered.map((r) => {
        const qi = _plBw.queue.indexOf(r.id);
        const chk = qi >= 0 ? 'checked' : '';
        const tag = qi >= 0 ? `<span class="g1-badge" style="background:#dcfce7;color:#166534">#${qi + 1}</span>` : '';
        return `<div class="motion-row" style="cursor:default;padding:6px 8px">
            <input type="checkbox" ${chk} onchange="plToggleRouteQueue('${r.id}')">
            ${tag}
            <div class="nm">${r.name || r.id}</div>
            <div class="meta">${(r.waypoints || []).length}点·${r.length_m || 0}m</div>
            <div class="act">
                <button type="button" onclick="plMoveRouteQueue('${r.id}',-1)">↑</button>
                <button type="button" onclick="plMoveRouteQueue('${r.id}',1)">↓</button>
                <button type="button" class="del" onclick="plDeleteSavedRoute('${r.id}')">删</button>
            </div>
        </div>`;
    }).join('');
}

function plToggleRouteQueue(id) {
    const i = _plBw.queue.indexOf(id);
    if (i >= 0) _plBw.queue.splice(i, 1); else _plBw.queue.push(id);
    _plRenderRouteList((_plBw.nav5020 && _plBw.nav5020.routes) || []);
    plDrawBwCanvas();
}
function plMoveRouteQueue(id, dir) {
    const i = _plBw.queue.indexOf(id);
    if (i < 0) return;
    const j = i + dir;
    if (j < 0 || j >= _plBw.queue.length) return;
    const t = _plBw.queue[i]; _plBw.queue[i] = _plBw.queue[j]; _plBw.queue[j] = t;
    _plRenderRouteList((_plBw.nav5020 && _plBw.nav5020.routes) || []);
}
async function plDeleteSavedRoute(id) {
    if (!confirm('删除路线 ' + id + '？')) return;
    _plBw.queue = _plBw.queue.filter((x) => x !== id);
    await plNavAction('routes/delete', { id });
}

async function plToggleVoice() {
    await plNavAction('voice', { enabled: !_plBw.voiceEnabled });
}
async function plSaveDraftRoute() {
    const pts = _plBw.parsed.length >= 2 ? _plBw.parsed : _plBw.draft;
    if (pts.length < 2) { showToast('请先在左侧黑白图上用滑鼠画一条虚拟线', 'error'); return; }
    const n = ((_plBw.nav5020 && _plBw.nav5020.routes) || []).length + 1;
    const rid = prompt('输入路线名称/编号（如 route_1 ~ route_6）：', 'route_' + n);
    if (!rid) return;
    const r = await fetch('/api/nav/routes/save', {
        method: 'POST', headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify({ id: rid, name: rid, points: pts, parse: true, check_map: false })
    });
    const d = await r.json();
    if (d.ok && d.route) {
        if (!_plBw.queue.includes(d.route.id)) _plBw.queue.push(d.route.id);
        plClearDraft();
        showToast('路线已保存：' + d.route.id, 'success');
        refreshRobotPlanner(false);
    } else {
        showToast(d.msg || '保存失败', 'error');
    }
}
async function plWalkDraft(dry) {
    const pts = _plBw.parsed.length >= 2 ? _plBw.parsed : _plBw.draft;
    if (pts.length < 2) { showToast('请先在黑白图上画一条虚拟线', 'error'); return; }
    if (!dry && !confirm('二次确认：让真机沿当前虚拟线以官方温和走跑小步态行走？（暂停时保持走跑态稳站不切模式）')) return;
    await plNavAction('patrol/walk_line', { points: pts, dry: !!dry, confirm_live: !dry });
}
async function plStartQueuePatrol(dry) {
    const allIds = ((_plBw.nav5020 && _plBw.nav5020.routes) || []).map((r) => r.id);
    const q = _plBw.queue.length ? _plBw.queue : allIds;
    if (!q.length) { showToast('请先保存并勾选至少一条路线', 'error'); return; }
    if (!dry && !confirm(`二次确认：真走执行路线队列 [${q.join(' → ')}]？（官方温和走跑步态，暂停保持稳站不切模式）`)) return;
    const loopMode = document.getElementById('pl-loop-mode')?.value || 'once';
    await plNavAction('patrol/start', { queue: q, loop_mode: loopMode, dry: !!dry, confirm_live: !dry });
}
async function plPauseAndCkpt() {
    await plNavAction('patrol/pause', { reason: '主控台暂停并存断点（保持走跑态稳站，未切模式）' });
}
async function plResumeCkpt(dry) {
    if (!dry && !confirm('二次确认：从断点恢复【真走执行】？')) return;
    await plNavAction('patrol/resume', { dry: !!dry, confirm_live: !dry });
}
async function plEnsureLidarStudio() {
    try {
        const r = await fetch('/api/lidar/studio/start', { method: 'POST' });
        const d = await r.json();
        showToast(d.msg || '黑白探测站已检查', d.ok ? 'success' : 'error');
        plPollBwLidar();
    } catch (e) { showToast('启动 8770 失败：' + e, 'error'); }
}

async function plNavSendGoal() {
    const x = Number(document.getElementById('pl-goal-x')?.value || 0);
    const y = Number(document.getElementById('pl-goal-y')?.value || 0);
    const name = (document.getElementById('pl-goal-name')?.value || '').trim() || `(${x},${y})`;
    if (!confirm(`确认派发避障导航目标「${name}」(${x}, ${y})？`)) return;
    await plNavAction('goal', { x, y, name });
}

async function plNavSendRoute() {
    const raw = (document.getElementById('pl-route-text')?.value || '').trim();
    const lines = raw.split(/\r?\n/).map(l => l.trim()).filter(Boolean);
    const points = [];
    for (let i = 0; i < lines.length; i++) {
        const parts = lines[i].split(/[,，\s]+/).filter(Boolean);
        if (parts.length < 2) {
            showToast(`第 ${i + 1} 行格式应为：点名,x,y`, 'error');
            return;
        }
        const hasName = isNaN(Number(parts[0]));
        const nm = hasName ? parts[0] : `航点${i + 1}`;
        const x = Number(hasName ? parts[1] : parts[0]);
        const y = Number(hasName ? parts[2] : parts[1]);
        if (isNaN(x) || isNaN(y)) {
            showToast(`第 ${i + 1} 行坐标不是数字`, 'error');
            return;
        }
        points.push({ name: nm, x, y });
    }
    if (!points.length) { showToast('请输入至少一个航点', 'error'); return; }
    if (!confirm(`确认派发 ${points.length} 个航点的避障路线？`)) return;
    await plNavAction('route', { points });
}

// =====================================================================
// 区块 2：键盘 + 鼠标摇杆操控（WASD/方向键/Q-E + 拖拽圆盘，松手即停）
// =====================================================================
let _plControlMode = 'btn';   // 'btn' | 'km'
let _plKmActiveDir = '';
let _plKmActiveKey = '';
let _plKmMouseDragging = false;
let _plKmBound = false;

const _PL_KEY_MAP = {
    KeyW: 'forward', ArrowUp: 'forward',
    KeyS: 'backward', ArrowDown: 'backward',
    KeyA: 'turn_left', ArrowLeft: 'turn_left',
    KeyD: 'turn_right', ArrowRight: 'turn_right',
    KeyQ: 'left',
    KeyE: 'right',
};

function _plIsTypingEl(el) {
    if (!el) return false;
    const tag = (el.tagName || '').toUpperCase();
    return tag === 'INPUT' || tag === 'TEXTAREA' || tag === 'SELECT' || !!el.isContentEditable;
}

function _plSetKeycapHighlight(dir, on) {
    document.querySelectorAll('#pl-km-pad .pl-keycap[data-km-dir]').forEach(btn => {
        if (!dir || btn.dataset.kmDir === dir) {
            btn.classList.toggle('active', !!on && btn.dataset.kmDir === dir);
        }
    });
}

function plSetControlMode(mode) {
    _plControlMode = mode === 'km' ? 'km' : 'btn';
    const isKm = _plControlMode === 'km';
    const btnPad = document.getElementById('pl-btn-pad');
    const kmPad = document.getElementById('pl-km-pad');
    const holdWrap = document.getElementById('pl-km-hold-wrap');
    const tabBtn = document.getElementById('pl-mode-btn');
    const tabKm = document.getElementById('pl-mode-km');
    if (btnPad) btnPad.classList.toggle('hidden', isKm);
    if (kmPad) kmPad.classList.toggle('hidden', !isKm);
    if (holdWrap) holdWrap.classList.toggle('hidden', !isKm);
    if (tabBtn) {
        tabBtn.style.background = isKm ? 'transparent' : '#fff';
        tabBtn.style.color = isKm ? '#64748b' : '#0f172a';
        tabBtn.style.boxShadow = isKm ? 'none' : '0 1px 2px rgba(15,23,42,.08)';
    }
    if (tabKm) {
        tabKm.style.background = isKm ? '#fff' : 'transparent';
        tabKm.style.color = isKm ? '#0f172a' : '#64748b';
        tabKm.style.boxShadow = isKm ? '0 1px 2px rgba(15,23,42,.08)' : 'none';
    }
    if (isKm) {
        _plKmEnsureBound();
        _plSetText('pl-step-feedback', '⌨️ 键鼠操控已就绪：按住 W/A/S/D/方向键 或拖拽右侧摇杆移动，松手即停');
    } else {
        if (_plKmActiveDir) _plKmStopNow('切回按钮点动');
        _plSetText('pl-step-feedback', '已切回按钮点动模式');
    }
}

async function _plKmStartDir(direction, customSpeed, customOmega) {
    const dry = !!(document.getElementById('pl-step-dry') && document.getElementById('pl-step-dry').checked);
    const hold = !!(document.getElementById('pl-km-hold') && document.getElementById('pl-km-hold').checked);
    const baseV = Math.max(0.18, Math.min(0.46, Number(document.getElementById('pl-step-v')?.value || 0.34)));
    const baseW = Math.max(0.26, Math.min(0.78, Number(document.getElementById('pl-step-w')?.value || 0.55)));
    const spd = Math.max(0.18, Math.min(0.46, Number(customSpeed || baseV)));
    const om = Math.max(0.26, Math.min(0.78, Number(customOmega || baseW)));
    const dist = hold ? 1.5 : Math.max(0.2, Math.min(2.5, Number(document.getElementById('pl-step-dist')?.value || 0.6)));
    const deg = hold ? 120 : Math.max(15, Math.min(180, Number(document.getElementById('pl-step-deg')?.value || 45)));

    _plKmActiveDir = direction;
    _plSetKeycapHighlight(direction, true);
    _plSetText('pl-step-feedback', `⌨️ ${direction}${dry ? ' (干跑)' : ''} | v=${spd.toFixed(2)} w=${om.toFixed(2)}${hold ? ' · 松手即停' : ''}`);
    try {
        const r = await fetch('/api/robot/move_step', {
            method: 'POST',
            headers: { 'Content-Type': 'application/json' },
            body: JSON.stringify({ direction, dist_m: dist, deg, speed: spd, omega: om, dry })
        });
        const d = await r.json();
        if (!d.ok) {
            _plSetText('pl-step-feedback', '⚠ ' + (d.msg || '执行失败'));
            if (d.estop_latched) _plKmStopNow('急停锁定中');
        }
    } catch (e) {
        _plSetText('pl-step-feedback', '✗ 请求失败：' + e);
    }
}

async function _plKmStopNow(reason) {
    _plKmActiveDir = '';
    _plKmActiveKey = '';
    _plSetKeycapHighlight('', false);
    const knob = document.getElementById('pl-mouse-knob');
    if (knob) knob.style.transform = 'translate(-50%,-50%)';
    const ro = document.getElementById('pl-mouse-readout');
    if (ro) ro.textContent = '按住拖拽操控 · 滚轮调速';
    try {
        await fetch('/api/robot/plan/stop', {
            method: 'POST',
            headers: { 'Content-Type': 'application/json' },
            body: '{}'
        });
        _plSetText('pl-step-feedback', '■ 已停步' + (reason ? `（${reason}）` : ''));
    } catch (e) {
        _plSetText('pl-step-feedback', '■ 已释放控制（动作桥未连接）');
    }
}

function _plKmKeyDown(e) {
    if (_plControlMode !== 'km' || currentTab !== 'planner') return;
    if (_plIsTypingEl(document.activeElement)) return;
    if (e.code === 'Space') {
        e.preventDefault();
        _plKmStopNow('空格停步');
        return;
    }
    const dir = _PL_KEY_MAP[e.code];
    if (!dir) return;
    e.preventDefault();
    if (e.repeat) return;
    if (_plKmActiveKey === e.code && _plKmActiveDir === dir) return;
    _plKmActiveKey = e.code;
    _plKmStartDir(dir);
}

function _plKmKeyUp(e) {
    if (_plControlMode !== 'km') return;
    const dir = _PL_KEY_MAP[e.code];
    if (!dir) return;
    const hold = !!(document.getElementById('pl-km-hold') && document.getElementById('pl-km-hold').checked);
    if (hold && (_plKmActiveKey === e.code || _plKmActiveDir === dir)) {
        _plKmStopNow('松键即停');
    } else if (_plKmActiveKey === e.code) {
        _plKmActiveKey = '';
        _plSetKeycapHighlight('', false);
    }
}

function _plKmEnsureBound() {
    if (_plKmBound) return;
    _plKmBound = true;
    document.addEventListener('keydown', _plKmKeyDown);
    document.addEventListener('keyup', _plKmKeyUp);
    window.addEventListener('blur', () => {
        if (_plKmActiveDir) _plKmStopNow('窗口失焦自动停步');
    });

    // 虚拟键帽鼠标/触控按住
    document.querySelectorAll('#pl-km-pad .pl-keycap').forEach(btn => {
        if (btn.dataset.kmStop) {
            btn.addEventListener('click', () => _plKmStopNow('点击停步'));
            return;
        }
        const dir = btn.dataset.kmDir;
        const down = (ev) => {
            ev.preventDefault();
            _plKmStartDir(dir);
        };
        const up = () => {
            const hold = !!(document.getElementById('pl-km-hold') && document.getElementById('pl-km-hold').checked);
            if (hold && _plKmActiveDir === dir) _plKmStopNow('松开停步');
        };
        btn.addEventListener('mousedown', down);
        btn.addEventListener('touchstart', down, { passive: false });
        btn.addEventListener('mouseup', up);
        btn.addEventListener('mouseleave', up);
        btn.addEventListener('touchend', up);
    });

    // 鼠标拖拽摇杆圆盘
    const pad = document.getElementById('pl-mouse-pad');
    const knob = document.getElementById('pl-mouse-knob');
    const ro = document.getElementById('pl-mouse-readout');
    if (!pad || !knob) return;

    const handleDrag = (clientX, clientY) => {
        const rect = pad.getBoundingClientRect();
        const cx = rect.left + rect.width / 2;
        const cy = rect.top + rect.height / 2;
        const maxR = rect.width / 2 - 24;
        let dx = clientX - cx;
        let dy = clientY - cy;
        const dist = Math.hypot(dx, dy);
        if (dist > maxR) {
            dx = (dx / dist) * maxR;
            dy = (dy / dist) * maxR;
        }
        knob.style.transform = `translate(calc(-50% + ${dx.toFixed(1)}px), calc(-50% + ${dy.toFixed(1)}px))`;
        const mag = Math.min(1, Math.hypot(dx, dy) / maxR);
        if (mag < 0.18) {
            if (_plKmActiveDir) _plKmStopNow('回中停步');
            if (ro) ro.textContent = '回中待命';
            return;
        }
        let dir = 'forward';
        if (Math.abs(dy) >= Math.abs(dx)) {
            dir = dy < 0 ? 'forward' : 'backward';
        } else {
            dir = dx < 0 ? 'turn_left' : 'turn_right';
        }
        const vScale = 0.22 + mag * 0.22;   // 0.22..0.44 m/s
        const wScale = 0.30 + mag * 0.42;   // 0.30..0.72 rad/s
        if (ro) ro.textContent = `${dir} · ${(mag * 100).toFixed(0)}% 力度`;
        if (_plKmActiveDir !== dir) {
            _plKmStartDir(dir, vScale, wScale);
        }
    };

    pad.addEventListener('mousedown', (e) => {
        e.preventDefault();
        _plKmMouseDragging = true;
        pad.style.cursor = 'grabbing';
        handleDrag(e.clientX, e.clientY);
    });
    window.addEventListener('mousemove', (e) => {
        if (!_plKmMouseDragging) return;
        handleDrag(e.clientX, e.clientY);
    });
    const endDrag = () => {
        if (!_plKmMouseDragging) return;
        _plKmMouseDragging = false;
        pad.style.cursor = 'grab';
        _plKmStopNow('松开摇杆即停');
    };
    window.addEventListener('mouseup', endDrag);
    pad.addEventListener('touchstart', (e) => {
        e.preventDefault();
        _plKmMouseDragging = true;
        const t = e.touches[0];
        if (t) handleDrag(t.clientX, t.clientY);
    }, { passive: false });
    window.addEventListener('touchmove', (e) => {
        if (!_plKmMouseDragging) return;
        const t = e.touches[0];
        if (t) handleDrag(t.clientX, t.clientY);
    }, { passive: true });
    window.addEventListener('touchend', endDrag);
    pad.addEventListener('wheel', (e) => {
        e.preventDefault();
        const vEl = document.getElementById('pl-step-v');
        if (!vEl) return;
        const cur = Number(vEl.value || 0.34);
        const nxt = Math.max(0.18, Math.min(0.46, cur + (e.deltaY < 0 ? 0.02 : -0.02)));
        vEl.value = nxt.toFixed(2);
        if (ro) ro.textContent = `当前线速 ${nxt.toFixed(2)} m/s`;
    }, { passive: false });
}
