/**
 * @file urdf.ts
 * @brief Reads from the description of a robot (URDF) the joints that have a range, and that range.
 *
 * It reads the text directly, without the XML reader of a browser, so that the same code runs in the tests.
 */

/** A joint that turns or slides between two limits. */
export interface Joint {
  name: string;
  kind: 'revolute' | 'prismatic';
  lower: number /**< lowest position [rad], or [m] for a joint that slides */;
  upper: number /**< highest position [rad] or [m] */;
  velocity: number /**< largest velocity [rad/s] or [m/s]; 0 when the description gives none */;
}

/**
 * Read one attribute of a tag.
 *
 * @param tag The text between `<name` and `>`.
 * @param name Name of the attribute.
 * @returns Its value, or nothing when the tag has no such attribute.
 */
function attribute(tag: string, name: string): string | undefined {
  return new RegExp(`\\s${name}\\s*=\\s*(?:"([^"]*)"|'([^']*)')`).exec(tag)?.slice(1).find((value) => value !== undefined);
}

/**
 * Read the joints that have a range.
 *
 * @param urdf The description of the robot.
 * @returns The joints that turn or slide and have a lower and an upper limit, in the order of the description.
 * Fixed joints, joints without limits, and joints that copy another one are left out.
 */
export function jointsOf(urdf: string): Joint[] {
  const text = urdf.replace(/<!--[\s\S]*?-->/g, '');
  const joints: Joint[] = [];
  for (const [, tag, inside = ''] of text.matchAll(/<joint\b([^>]*?)(?:\/>|>([\s\S]*?)<\/joint>)/g)) {
    const name = attribute(tag, 'name');
    const kind = attribute(tag, 'type');
    const limit = /<limit\b([^>]*)>/.exec(inside)?.[1];
    if (!name || (kind !== 'revolute' && kind !== 'prismatic') || limit === undefined || /<mimic\b/.test(inside)) {
      continue;
    }
    const lower = Number(attribute(limit, 'lower'));
    const upper = Number(attribute(limit, 'upper'));
    const velocity = Number(attribute(limit, 'velocity') ?? 0);
    if (Number.isFinite(lower) && Number.isFinite(upper) && upper > lower) {
      joints.push({ name, kind, lower, upper, velocity: Number.isFinite(velocity) ? velocity : 0 });
    }
  }
  return joints;
}
