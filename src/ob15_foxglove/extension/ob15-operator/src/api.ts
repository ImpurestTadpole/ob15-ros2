import {
  doTaskOutcome,
  errorOutcome,
  goRequest,
  saveMapRequest,
  saveOutcome,
  savePositionRequest,
  taskRequest,
  triggerOutcome,
} from "./logic";
import { SERVICES, type Outcome } from "./types";

export type Call = (service: string, request: unknown) => Promise<unknown>;

const SHORT_S = 20;
const SAVE_MAP_S = 130; // slam_toolbox saves with up to two 30 s tries per file

function withTimeout<T>(p: Promise<T>, seconds: number, what: string): Promise<T> {
  return new Promise<T>((resolve, reject) => {
    const t = setTimeout(() => reject(new Error(`no reply from ${what} after ${seconds} s`)), seconds * 1000);
    p.then(
      (v) => {
        clearTimeout(t);
        resolve(v);
      },
      (e: unknown) => {
        clearTimeout(t);
        reject(e instanceof Error ? e : new Error(String(e)));
      },
    );
  });
}

/** Every button of the panel is one of these calls; each returns what to show, never throws. */
export class OperatorApi {
  constructor(
    private readonly call: Call | undefined,
    private readonly now: () => number = () => Date.now(),
  ) {}

  private async run(service: string, request: unknown, seconds: number, toOutcome: (raw: unknown, now: number) => Outcome): Promise<Outcome> {
    if (!this.call) {
      return errorOutcome(new Error("service calls are not available on this connection (use the Foxglove WebSocket connection to the robot)"), this.now());
    }
    try {
      return toOutcome(await withTimeout(this.call(service, request), seconds, service), this.now());
    } catch (e) {
      return errorOutcome(e, this.now());
    }
  }

  goToPosition(name: string, dryRun: boolean): Promise<Outcome> {
    return this.run(SERVICES.doTask, goRequest(name, dryRun), SHORT_S, doTaskOutcome);
  }
  task(name: string, dryRun: boolean): Promise<Outcome> {
    return this.run(SERVICES.doTask, taskRequest(name, dryRun), SHORT_S, doTaskOutcome);
  }
  savePosition(name: string, overwrite: boolean): Promise<Outcome> {
    return this.run(SERVICES.savePosition, savePositionRequest(name, overwrite), SHORT_S, saveOutcome);
  }
  saveMap(name: string, overwrite: boolean): Promise<Outcome> {
    return this.run(SERVICES.saveMap, saveMapRequest(name, overwrite), SAVE_MAP_S, saveOutcome);
  }
  stop(): Promise<Outcome> {
    return this.run(SERVICES.stop, {}, SHORT_S, triggerOutcome);
  }
}
