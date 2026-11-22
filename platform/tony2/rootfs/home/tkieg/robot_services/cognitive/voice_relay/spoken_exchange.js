(function (root) {
    'use strict';
    function render(doc, packet) {
        for (const panel of doc.querySelectorAll('[data-audio-robot]')) {
            const data = packet?.robots?.[panel.dataset.audioRobot];
            if (!data || typeof data.transcript !== 'string') continue;
            const heard = panel.querySelector('[data-speech="transcript"]');
            const details = panel.querySelector('[data-speech="association"]');
            if (!heard || !details) continue;
            heard.textContent = `Heard: ${data.transcript}`;
            heard.title = data.transcript;
            const route = data.routing || {}, direction = data.direction_association || {};
            const bearing = direction.status === 'ASSOCIATED' ?
                `${direction.calibrated_degrees}° ${direction.direction}` : 'DIRECTION_UNKNOWN';
            details.textContent = `To: ${route.intended_recipient || 'not explicitly addressed'} · ${route.recognized_intent || 'UNRECOGNIZED'} · Utterance DoA: ${bearing}`;
            details.title = 'Direction from this microphone capture interval; separate from the retained dashboard bearing.';
        }
    }
    if (typeof module !== 'undefined') module.exports = {render};
    if (!root.document) return;
    let pending = false, stopped = false;
    async function poll() {
        if (stopped || pending || root.document.hidden) return;
        pending = true;
        const controller = new root.AbortController();
        const deadline = root.setTimeout(() => controller.abort(), 2000);
        try {
            const response = await root.fetch('/onboard-voice/exchange', {cache:'no-store', signal:controller.signal});
            if (response.ok && !stopped) render(root.document, await response.json());
        } catch (_) {} finally {pending = false; root.clearTimeout(deadline);}
    }
    const timer = root.setInterval(poll, 1000);
    root.addEventListener('pagehide', () => {stopped = true; root.clearInterval(timer);});
    poll();
})(typeof window === 'undefined' ? globalThis : window);
