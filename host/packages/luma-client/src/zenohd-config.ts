export interface ZenohdSidecarConfigOptions {
  /** Must explicitly bind IPv4 loopback on Windows to avoid IPV6_V6ONLY=1 ws://127.0.0.1 failures. */
  websocketPort?: string;
  /** Optional explicit RK3588 peer endpoint fallback for direct Ethernet setups. */
  fallbackPeerEndpoint?: string;
  enableMulticast?: boolean;
}

export interface ZenohdSidecarConfig {
  mode: 'peer';
  scouting: {
    multicast: {
      enabled: boolean;
      interface: 'auto';
    };
  };
  connect: {
    endpoints: string[];
  };
  transport: {
    shared_memory: {
      enabled: false;
    };
  };
  plugins: {
    remote_api: {
      websocket_port: string;
    };
  };
}

/**
 * Generates a Windows-safe zenohd 1.10.2 sidecar configuration for `@eclipse-zenoh/zenoh-ts`.
 * Explicitly binds `127.0.0.1:10000` (fixing Windows IPV6_V6ONLY=1 1006 rejection AND
 * blocking untrusted LAN access to the local WebSocket bridge).
 */
export function buildZenohdSidecarConfig(
  opts: ZenohdSidecarConfigOptions = {},
): ZenohdSidecarConfig {
  const wsBind = opts.websocketPort?.trim() || '127.0.0.1:10000';
  const fallbackPeer = opts.fallbackPeerEndpoint?.trim() || 'tcp/luma-arm.local:7447';

  return {
    mode: 'peer',
    scouting: {
      multicast: {
        enabled: opts.enableMulticast ?? true,
        interface: 'auto',
      },
    },
    connect: {
      endpoints: [fallbackPeer],
    },
    transport: {
      shared_memory: {
        enabled: false,
      },
    },
    plugins: {
      remote_api: {
        websocket_port: wsBind,
      },
    },
  };
}
