// Each socket starts with an authoritative snapshot. Missing revisions reconnect.
export function connect(onState, onConnection) {
  let socket, reconnect, stopped = false, revision = -1, service = null, trial = null, trail = [];
  function open() {
    if (stopped) return;
    onConnection('Connecting', false);
    socket = new WebSocket(`${location.protocol === 'https:' ? 'wss' : 'ws'}://${location.host}/ws`);
    socket.onmessage = ({data}) => {
      try {
        const state = JSON.parse(data);
        if (state.schema_version !== 1 || !Number.isInteger(state.revision)) throw new Error('Unsupported feed');
        if (revision >= 0 && (state.revision !== revision + 1 || state.service_id !== service)) throw new Error('Feed resync required');
        const nextTrial = JSON.stringify(state.trial);
        if (state.trail) trail = state.trail;
        else if (nextTrial !== trial) throw new Error('Trial resync required');
        else if (state.trail_delta) {
          const delta = state.trail_delta;
          if (delta.segment !== trail.length - 1 || trail[delta.segment].length !== delta.offset) throw new Error('Trail resync required');
          trail[delta.segment].push(...delta.segments[0]);
          trail.push(...delta.segments.slice(1));
        }
        revision = state.revision; service = state.service_id; trial = nextTrial;
        onConnection('Connected', true);
        onState({...state, trail});
      } catch (error) { socket.close(); }
    };
    socket.onerror = () => socket.close();
    socket.onclose = () => {
      revision = -1; service = null; trial = null; trail = [];
      onConnection('Disconnected · reconnecting', false);
      if (!stopped) reconnect = setTimeout(open, 1500);
    };
  }
  open();
  return () => { stopped = true; clearTimeout(reconnect); socket?.close(); };
}
