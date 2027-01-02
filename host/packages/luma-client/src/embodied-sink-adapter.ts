import {
  ZENOH_KEYS,
  type ArmStateMsg,
  type DeskObjectsMsg,
  type EmbodiedCueCommand,
  type SceneStateMsg,
  type SkillDomainEvent,
} from '@luma/contracts';
import type { LumaBridgeClient } from './luma-client.js';

export interface TelemetrySinkTarget {
  ingestDeskObjects(msg: DeskObjectsMsg): void;
  ingestSceneState(msg: SceneStateMsg): void;
  ingestSkillEvent?(evt: SkillDomainEvent): void;
  ingestArmState?(msg: ArmStateMsg): void;
}

/**
 * Adapts LumaBridgeClient to DualBrainOrchestrator's EmbodiedActionSink contract
 * and optionally forwards board telemetry into DeskMemoryStore.
 */
export class LumaClientEmbodiedSink {
  private readonly client: LumaBridgeClient;
  private readonly unsubs: Array<() => void> = [];

  constructor(client: LumaBridgeClient) {
    this.client = client;
  }

  public attachMemoryTarget(target: TelemetrySinkTarget): void {
    this.unsubs.push(
      this.client.subscribeJsonTelemetry<DeskObjectsMsg>(ZENOH_KEYS.deskObjects, (msg) => {
        target.ingestDeskObjects(msg);
      }),
    );
    this.unsubs.push(
      this.client.subscribeJsonTelemetry<SceneStateMsg>(ZENOH_KEYS.sceneState, (msg) => {
        target.ingestSceneState(msg);
      }),
    );
    if (typeof target.ingestSkillEvent === 'function') {
      this.unsubs.push(
        this.client.subscribeJsonTelemetry<SkillDomainEvent>(ZENOH_KEYS.skillEvent, (evt) => {
          target.ingestSkillEvent?.(evt);
        }),
      );
    }
    if (typeof target.ingestArmState === 'function') {
      this.unsubs.push(
        this.client.subscribeJsonTelemetry<ArmStateMsg>(ZENOH_KEYS.armState, (msg) => {
          target.ingestArmState?.(msg);
        }),
      );
    }
  }

  public async expressState(cmd: EmbodiedCueCommand): Promise<Record<string, unknown>> {
    const resp = await this.client.expressState(cmd);
    return this.parseResponse(resp.code, resp.message, resp.result_json);
  }

  public async snapCamera(camera: 'global' | 'wrist'): Promise<{ base64Jpeg?: string; message: string }> {
    const resp = await this.client.snapCamera(camera);
    if (resp.code !== 'ok') {
      return { message: resp.message || `snap_camera failed: ${resp.code}` };
    }
    try {
      const parsed = JSON.parse(resp.result_json) as { jpeg_b64?: string; has_image?: boolean };
      return {
        base64Jpeg: parsed.has_image && parsed.jpeg_b64 ? parsed.jpeg_b64 : undefined,
        message: parsed.has_image ? `已截取${camera === 'wrist' ? '腕眼' : '全局眼'}实时帧` : '无可用图像帧',
      };
    } catch {
      return { message: 'snap_camera 响应解析失败' };
    }
  }

  public async spotlightPoint(args: {
    x_mm: number;
    y_mm: number;
    light_pct: number;
    ttl_ms: number;
  }): Promise<Record<string, unknown>> {
    const resp = await this.client.spotlightPoint(args);
    return this.parseResponse(resp.code, resp.message, resp.result_json);
  }

  public async runSkill(
    skill: 'tidy_desk' | 'reading_assist' | 'home' | 'stop',
    options?: { preserve_claw?: boolean; hold_current_pose?: boolean; reason?: string },
  ): Promise<Record<string, unknown>> {
    const resp = await this.client.runSkill(skill, options);
    return this.parseResponse(resp.code, resp.message, resp.result_json);
  }

  public detach(): void {
    while (this.unsubs.length) {
      this.unsubs.pop()?.();
    }
  }

  private parseResponse(code: string, message: string, resultJson: string): Record<string, unknown> {
    if (code !== 'ok') {
      return { ok: false, code, message };
    }
    try {
      return JSON.parse(resultJson) as Record<string, unknown>;
    } catch {
      return { ok: true, message };
    }
  }
}
