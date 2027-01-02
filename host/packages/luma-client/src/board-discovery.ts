import crypto from 'node:crypto';
import dgram from 'node:dgram';
import os from 'node:os';
import {
  BOARD_DISCOVERY_DEFAULT_PORT,
  BOARD_DISCOVERY_PROBE_MAGIC,
  BOARD_DISCOVERY_REPLY_MAGIC,
  UDP_AUDIO_DEFAULT_PORT,
} from '@luma/contracts';
import { TCP_BRIDGE_DEFAULT_PORT } from './tcp-json-bridge-adapter.js';

export interface DiscoveredBoardInfo {
  host: string;
  boardId: string;
  tcpPort: number;
  udpAudioPort: number;
  discoveryPort: number;
  simSilent: boolean;
  dryRun: boolean;
  version: string;
  elapsedMs: number;
}

export interface BoardDiscoveryOptions {
  /** Target UDP discovery port on the board (default 17449). */
  discoveryPort?: number;
  /** Total discovery budget in milliseconds (default 420ms, strictly < 500ms). */
  timeoutMs?: number;
  /** Retry interval inside the timeout window (default 110ms). */
  retryIntervalMs?: number;
  /** Optional explicit candidate hosts/broadcast IPs (overrides interface auto-scan when set). */
  targets?: readonly string[];
  /** Additional candidate IPs appended to auto-scanned subnet broadcasts. */
  extraCandidates?: readonly string[];
  /** Optional local interface bind host (default '0.0.0.0'). */
  bindHost?: string;
}

export interface ResolveBoardEndpointOptions extends BoardDiscoveryOptions {
  /** Raw `--board-ip` value (e.g. `'auto'`, `'192.168.1.48'`, or `undefined`). */
  boardIp?: string;
  /** Fallback IP used if `'auto'` discovery times out (pass `undefined` to throw on timeout). */
  fallbackHost?: string;
  /** Default TCP bridge port when not advertised or when using explicit/fallback IP. */
  defaultTcpPort?: number;
  /** Default UDP audio port when not advertised or when using explicit/fallback IP. */
  defaultUdpAudioPort?: number;
}

export interface ResolvedBoardEndpoint {
  host: string;
  tcpPort: number;
  udpAudioPort: number;
  source: 'explicit' | 'discovered' | 'fallback';
  elapsedMs: number;
  discovered?: DiscoveredBoardInfo;
}

function ipv4ToUint32(ip: string): number | null {
  const parts = ip.trim().split('.');
  if (parts.length !== 4) return null;
  let out = 0;
  for (const part of parts) {
    if (!/^\d+$/.test(part)) return null;
    const n = Number.parseInt(part, 10);
    if (!Number.isInteger(n) || n < 0 || n > 255) return null;
    out = ((out << 8) | n) >>> 0;
  }
  return out >>> 0;
}

function uint32ToIpv4(num: number): string {
  const v = num >>> 0;
  return `${(v >>> 24) & 0xff}.${(v >>> 16) & 0xff}.${(v >>> 8) & 0xff}.${v & 0xff}`;
}

/**
 * Computes the directed IPv4 subnet broadcast address (e.g. `192.168.1.33` + `255.255.255.0` -> `192.168.1.255`)
 * so multi-NIC Windows hosts (Wi-Fi + WSL Hyper-V + VPN TUN) reliably reach the physical RK3588 LAN subnet.
 */
export function computeIpv4BroadcastAddress(ip: string, netmask: string): string | null {
  const ipNum = ipv4ToUint32(ip);
  const maskNum = ipv4ToUint32(netmask);
  if (ipNum === null || maskNum === null || maskNum === 0xffffffff) return null;
  const bcast = ((ipNum & maskNum) | (~maskNum >>> 0)) >>> 0;
  return uint32ToIpv4(bcast);
}

export function collectDiscoveryTargets(extraCandidates: readonly string[] = []): string[] {
  const targets = new Set<string>();
  for (const candidate of extraCandidates) {
    const trimmed = candidate.trim();
    if (trimmed) targets.add(trimmed);
  }

  const ifaces = os.networkInterfaces();
  for (const entries of Object.values(ifaces)) {
    if (!entries) continue;
    for (const entry of entries) {
      if (entry.family !== 'IPv4' || entry.internal) continue;
      const directed = computeIpv4BroadcastAddress(entry.address, entry.netmask);
      if (directed) targets.add(directed);
    }
  }

  targets.add('127.0.0.1');
  targets.add('255.255.255.255');
  return [...targets];
}

export async function discoverBoard(
  opts: BoardDiscoveryOptions = {},
): Promise<DiscoveredBoardInfo | null> {
  const discoveryPort = opts.discoveryPort ?? BOARD_DISCOVERY_DEFAULT_PORT;
  const timeoutMs = Math.max(40, opts.timeoutMs ?? 420);
  const retryIntervalMs = Math.max(25, opts.retryIntervalMs ?? 110);
  const bindHost = opts.bindHost ?? '0.0.0.0';
  const targets =
    opts.targets && opts.targets.length > 0
      ? [...opts.targets]
      : collectDiscoveryTargets(opts.extraCandidates);

  const nonce = crypto.randomBytes(8).toString('hex');
  const probePayload = Buffer.from(
    JSON.stringify({
      magic: BOARD_DISCOVERY_PROBE_MAGIC,
      nonce,
    }),
    'utf8',
  );

  const startMs = performance.now();
  const socket = dgram.createSocket('udp4');

  return new Promise<DiscoveredBoardInfo | null>((resolve) => {
    let settled = false;
    let retryTimer: NodeJS.Timeout | null = null;
    let deadlineTimer: NodeJS.Timeout | null = null;

    const finish = (result: DiscoveredBoardInfo | null) => {
      if (settled) return;
      settled = true;
      if (retryTimer) {
        clearInterval(retryTimer);
        retryTimer = null;
      }
      if (deadlineTimer) {
        clearTimeout(deadlineTimer);
        deadlineTimer = null;
      }
      try {
        socket.removeAllListeners();
        socket.on('error', () => {});
        socket.close();
      } catch {
        // Ignore teardown races.
      }
      resolve(result);
    };

    socket.on('error', () => {
      finish(null);
    });

    socket.on('message', (msg, rinfo) => {
      if (settled) return;
      let parsed: Record<string, unknown>;
      try {
        parsed = JSON.parse(msg.toString('utf8')) as Record<string, unknown>;
      } catch {
        return;
      }
      if (parsed.magic !== BOARD_DISCOVERY_REPLY_MAGIC) return;
      if (typeof parsed.nonce === 'string' && parsed.nonce !== '' && parsed.nonce !== nonce) {
        return;
      }

      const tcpPort =
        typeof parsed.tcp_port === 'number' && parsed.tcp_port > 0 && parsed.tcp_port <= 65535
          ? parsed.tcp_port
          : TCP_BRIDGE_DEFAULT_PORT;
      const udpAudioPort =
        typeof parsed.udp_audio_port === 'number' &&
        parsed.udp_audio_port > 0 &&
        parsed.udp_audio_port <= 65535
          ? parsed.udp_audio_port
          : UDP_AUDIO_DEFAULT_PORT;
      const respDiscPort =
        typeof parsed.discovery_port === 'number' &&
        parsed.discovery_port > 0 &&
        parsed.discovery_port <= 65535
          ? parsed.discovery_port
          : discoveryPort;

      finish({
        host: rinfo.address,
        boardId: typeof parsed.board_id === 'string' ? parsed.board_id : 'luma-rk3588',
        tcpPort,
        udpAudioPort,
        discoveryPort: respDiscPort,
        simSilent: Boolean(parsed.sim_silent),
        dryRun: parsed.dry_run === undefined ? true : Boolean(parsed.dry_run),
        version: typeof parsed.version === 'string' ? parsed.version : 'v4',
        elapsedMs: Math.round((performance.now() - startMs) * 10) / 10,
      });
    });

    deadlineTimer = setTimeout(() => {
      finish(null);
    }, timeoutMs);
    deadlineTimer.unref?.();

    const sendProbes = () => {
      if (settled) return;
      for (const target of targets) {
        try {
          socket.send(probePayload, discoveryPort, target, () => {});
        } catch {
          // Ignore unreachable broadcast interfaces.
        }
      }
    };

    socket.bind(0, bindHost, () => {
      if (settled) return;
      try {
        socket.setBroadcast(true);
      } catch {
        // Loopback-only environments may disallow setBroadcast.
      }
      sendProbes();
      retryTimer = setInterval(sendProbes, retryIntervalMs);
      retryTimer.unref?.();
    });
  });
}

export async function resolveBoardEndpoint(
  opts: ResolveBoardEndpointOptions,
): Promise<ResolvedBoardEndpoint> {
  const defaultTcpPort = opts.defaultTcpPort ?? TCP_BRIDGE_DEFAULT_PORT;
  const defaultUdpAudioPort = opts.defaultUdpAudioPort ?? UDP_AUDIO_DEFAULT_PORT;
  const raw = opts.boardIp?.trim();

  if (raw && raw.toLowerCase() !== 'auto') {
    return {
      host: raw,
      tcpPort: defaultTcpPort,
      udpAudioPort: defaultUdpAudioPort,
      source: 'explicit',
      elapsedMs: 0,
    };
  }

  const startMs = performance.now();
  const discovered = await discoverBoard(opts);
  if (discovered) {
    return {
      host: discovered.host,
      tcpPort: discovered.tcpPort,
      udpAudioPort: discovered.udpAudioPort,
      source: 'discovered',
      elapsedMs: discovered.elapsedMs,
      discovered,
    };
  }

  const elapsedMs = Math.round((performance.now() - startMs) * 10) / 10;
  const fallback = opts.fallbackHost?.trim();
  if (fallback) {
    return {
      host: fallback,
      tcpPort: defaultTcpPort,
      udpAudioPort: defaultUdpAudioPort,
      source: 'fallback',
      elapsedMs,
    };
  }

  throw new Error(
    `Board auto-discovery timed out after ${elapsedMs}ms on UDP :${
      opts.discoveryPort ?? BOARD_DISCOVERY_DEFAULT_PORT
    } (pass --board-ip <ip> or --board-fallback-ip <ip>).`,
  );
}
