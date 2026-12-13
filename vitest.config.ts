import { defineConfig } from 'vitest/config';

export default defineConfig({
  test: {
    // Only this checkout's tests: agent worktrees live under .claude/worktrees and carry their own copies.
    include: ['tests/**/*.test.ts'],
    exclude: ['node_modules/**', '.claude/**', 'dist/**', 'sandbox/dist/**'],
  },
});
