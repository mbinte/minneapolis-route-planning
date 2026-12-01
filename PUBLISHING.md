# Publish the project to GitHub from a terminal

## 1. Get the tools and extract the package

Install [Git](https://git-scm.com/downloads) and [GitHub CLI](https://cli.github.com/). Open a new terminal and check that both commands are available.

```sh
git --version
gh --version
```

Extract `Minneapolis_Route_Planning_GitHub.zip`. Open the extracted `minneapolis-route-planning` folder in your terminal. This is the folder that contains `README.md` and `requirements.txt`.

On Windows PowerShell, if you extracted the archive directly into Downloads, run:

```powershell
cd "$HOME\Downloads\minneapolis-route-planning"
Get-ChildItem
```

On macOS or Linux, if you extracted it into Downloads, run:

```sh
cd "$HOME/Downloads/minneapolis-route-planning"
ls
```

Adjust the path if you extracted it somewhere else.

## 2. Sign in and commit the files

```sh
gh auth login --hostname github.com --git-protocol https --web
gh auth status
gh auth setup-git
git init -b main
git add .
git status --short
```

Complete the sign-in flow in your browser. Review the staged files before committing. The README, publishing guide, dependency list, and source files should be present. The course maps and generated local results are ignored.

```sh
git commit -m "Add CSCI 5511 Minneapolis route planning project"
```

If Git asks for your author name and email, configure them for this repository and rerun the commit.

```sh
git config user.name "Your Name"
git config user.email "YOUR_GITHUB_EMAIL_OR_NOREPLY_ADDRESS"
```

## 3. Create the repository and push

If you have not created the repository yet, run the following command. Change `--private` to `--public` if you intend to make the project public.

```sh
gh repo create minneapolis-route-planning --private --source=. --remote=origin --push
gh repo view --json url --jq .url
```

If you already created an empty GitHub repository, use its URL and push to it instead of running `gh repo create`.

```sh
git remote add origin https://github.com/YOUR-USERNAME/minneapolis-route-planning.git
git push -u origin main
gh repo view --json url --jq .url
```

Copy the printed URL into the code repository paragraph in `Final_Report.tex` in your separate report folder, replacing `[URL TBD]` with `\url{https://github.com/YOUR-USERNAME/minneapolis-route-planning}`. Recompile the report to include the clickable link. If the repository is private and someone needs to open the link, grant that person access first.

For later updates, run `git add` on the files you changed, commit, and run `git push`.
