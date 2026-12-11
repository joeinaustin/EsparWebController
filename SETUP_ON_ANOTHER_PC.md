# Open EsparWebController on Another PC

These steps are for a Windows computer with VS Code and Git for Windows
installed. The repository is private, so sign in with the GitHub account that
has access to it.

## Clone and open the project

1. Start VS Code and sign in to GitHub using the **Accounts** menu if prompted.
   When Git Credential Manager opens a browser for authentication, sign in
   there. Never paste your password or access token into a chat or repository.
2. Press **Ctrl+Shift+P**, run **Git: Clone**, and enter:

   ```text
   https://github.com/joeinaustin/EsparWebController.git
   ```

3. Choose the `Documents\Arduino` folder as the parent destination. If that
   folder does not exist, create it first. VS Code will create the
   `EsparWebController` project folder inside it.
4. Choose **Open** when VS Code asks whether to open the cloned repository.
   If prompted about trusting the authors, review and confirm the project.
5. In VS Code's Explorer, click `SETUP_ON_ANOTHER_PC.md` to open these
   instructions. The file is also available on GitHub at:
   <https://github.com/joeinaustin/EsparWebController/blob/main/SETUP_ON_ANOTHER_PC.md>

If `Documents\Arduino\EsparWebController` already exists, do not overwrite it.
Choose another destination or inspect the existing folder first.

## Create this PC's local Wi-Fi settings

The actual `secrets.h` file is intentionally not stored in Git. From the
VS Code terminal, opened in the project folder, run:

```powershell
Copy-Item secrets.example.h secrets.h
```

Open `secrets.h` locally and replace the example AP name and placeholder
password with this PC's settings. Do not paste the real password into Copilot
Chat, and do not stage or commit `secrets.h`. Verify Git ignores it:

```powershell
git check-ignore -v secrets.h
git status --short
```

The first command should identify `secrets.h` as ignored. The second should not
list `secrets.h`.

## Sync changes when switching PCs

Use one computer at a time:

* Before leaving a computer, save your work, commit changes in VS Code Source
  Control, then choose **Sync Changes** and confirm the push completes.
* On the next computer, choose **Sync Changes** or run
  `git pull --ff-only origin main` before editing.
* After editing, commit and push before switching back.

If Git reports a conflict, do not force-push. Resolve the conflict in VS Code
or ask for help.
