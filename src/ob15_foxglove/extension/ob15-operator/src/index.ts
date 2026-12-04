import type { ExtensionContext } from "@foxglove/extension";

import { initOperatorPanel } from "./Panel";

export function activate(extensionContext: ExtensionContext): void {
  extensionContext.registerPanel({ name: "OB15 Operator", initPanel: initOperatorPanel });
}
