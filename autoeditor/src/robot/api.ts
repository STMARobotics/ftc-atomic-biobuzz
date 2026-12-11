import type { Live, RobotState, Shared } from "./types";

async function request(
  method: string,
  url: string,
  body?: string,
): Promise<string> {
  const response = await fetch(url, {
    method,
    body,
    cache: "no-store",
    signal: AbortSignal.timeout(4000),
  });
  const text = await response.text();
  if (!response.ok) throw new Error(text || `error ${response.status}`);
  return text;
}

const autoUrl = (name: string) => `api/auto?name=${encodeURIComponent(name)}`;

export const api = {
  state: async (): Promise<RobotState> =>
    JSON.parse(await request("GET", "api/state")),
  live: async (): Promise<Live> => JSON.parse(await request("GET", "api/live")),
  readAuto: (name: string) => request("GET", autoUrl(name)),
  saveAuto: async (
    name: string,
    body: string,
  ): Promise<{ problems: string[] }> =>
    JSON.parse(await request("PUT", autoUrl(name), body)),
  /** Back to the code's version, or gone if the code doesn't have it. */
  deleteAuto: (name: string) => request("DELETE", autoUrl(name)),
  /** As written in the file, so saving it again keeps the order of things. */
  readShared: async (): Promise<Partial<Shared>> =>
    JSON.parse(await request("GET", "api/shared")),
  saveShared: (body: string) => request("PUT", "api/shared", body),
  revertShared: () => request("DELETE", "api/shared"),
};
