# Repository-specific Copilot instructions

## Updating this project from GitHub

When the user says "update from GitHub", "sync this project", or asks to pull
the latest version:

1. If this repository is open, run
   `powershell -NoProfile -ExecutionPolicy Bypass -File .\scripts\update-from-github.ps1`.
2. Do not replace the script with `reset`, forced checkout, `clean`, stash, or
   any other operation that could hide or discard local work.
3. If the script refuses because the working tree is dirty, the branch has
   unpushed commits, or the remote is not the expected repository, stop and
   explain the exact reason. Do not automatically commit, push, stash, or
   discard changes.
4. After a successful update, read `HANDOFF.md` and summarize the latest
   project state and next recommended step. Do not build, upload firmware, or
   change hardware unless the user asks.
5. If the user has not cloned this project on the computer yet, provide the
   one-time command
   `git clone https://github.com/joeinaustin/EsparWebController.git`
   and have them open the cloned folder in VS Code. Then run the update
   procedure above.
