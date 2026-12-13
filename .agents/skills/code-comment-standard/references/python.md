# Python Comment and Docstring Rules

Apply these Python-specific rules together with every common rule in
`../SKILL.md`. Do not apply the syntax in this file to other languages unless
their own reference explicitly adopts it.

## Private-function placement

- When writing Python code, do not define functions whose names begin with `_`
  in scripts whose filenames contain `main` (for example, `main.py` or
  `strap_insertion_main.py`). Place these functions in an appropriate module
  whose filename does not contain `main` and import them where needed.

## Module overview

- After modifying a Python script, inspect its module-level overview comment or
  docstring. Update it when the change affects the script's stated purpose,
  responsibilities, or main flow, or when the overview is inaccurate,
  incomplete, or misleading.
- If a modified script has no module-level overview, assess whether one is needed
  to explain the script's purpose or safety-relevant context. Do not add an empty
  or purely formulaic overview solely to satisfy this rule.

## Public-function inventory

For every new or modified Python script that defines public top-level functions,
include a `公开函数 / Public functions:` section in the module-level overview
comment or docstring. Follow the format used in
`src/func/skill/strap_insertion/strap_projection_geometry.py`:

- List each public function by its exact name.
- Give each function a concise, one-sentence bilingual summary with Chinese first
  and English second.
- Exclude underscore-prefixed private helpers.
- Keep the list synchronized when public functions are added, removed, renamed,
  or behaviorally changed.

## Hash-prefix convention

When `#` introduces Python source-comment content, classify the content by
purpose:

- Use two hash characters followed by one space (`## `) for human-readable text
  that explains code. Apply this to standalone and inline explanatory comments,
  including both lines of a bilingual comment.
- Use one hash character followed by one space (`# `) only when temporarily
  commenting out Python code. Preserve the disabled code after that prefix.
- Do not treat the single-hash form as permission to retain dead code. Remove or
  restore temporarily disabled code when the task or repository rules require it.
- Do not rewrite unrelated existing comments solely to migrate their prefixes.
- Preserve fixed-syntax directives and metadata exactly, including shebangs,
  source-encoding declarations, linter suppressions such as `# noqa`, type-checker
  directives such as `# type: ignore`, and other tool-recognized forms.
- Do not apply this prefix distinction to docstrings.

Basic distinction:

```python
## your comments
# var=1
```

Use this bilingual form:

```python
## 将点从相机坐标系转换到世界坐标系。
## Transform the point from the camera frame to the world frame.
```
