---
name: code-comment-standard
description: Inspect and maintain source-code comments and source documentation after every code modification in this repository. Apply the language-independent prompt-synthesis, evidence, bilingual, terminology, conflict-handling, and comment-handoff rules, then load language-specific references such as the Python comment and docstring standard when relevant. Also use for explicit comment-quality requests. Do not use for README files, general prose documentation, commit messages, or user-facing copy.
---

# Code Comment for Better Inline Understanding V5

Keep source-code comments and source documentation accurate, useful, and
proportional to the code they explain. Treat them as part of the same change as
the code they describe; do not leave them stale, incomplete, or misleading.
Apply more specific directory guidance before these defaults when both apply.

## Skill version maintenance

- Treat the `V<number>` suffix in this file's top-level Markdown heading as the
  skill version.
- Every time this `SKILL.md` file's instructional content is modified, increment
  that version by exactly one. For example, the next content modification after
  `V3` must change the heading to `V4` in the same edit.
- Do not increment the version when merely reading or validating the file without
  changing its content.

## Language routing

Apply every language-independent rule in this file. Then load only the reference
that matches the source language being changed:

- For Python source files, read [references/python.md](references/python.md)
  completely before creating, editing, reviewing, or removing comments or
  docstrings.
- For other languages, apply this common standard and the repository's existing
  conventions. Do not borrow Python-specific syntax or documentation structure;
  add a dedicated language reference when a distinct standard is needed.

## Primary purpose and evidence standard

The primary purpose of a comment is to restate, with correct logical structure,
the relevant requirement expressed in the user's prompts and the way the final
code implements that requirement. Write only facts that are certain and behavior
that the inspected code actually implements.

- Use the user prompts to establish the requested outcome, intent, terminology,
  and constraints.
- Use the final code to establish the implementation method and actual behavior.
- Include a claim only when its meaning is unambiguous and consistent with the
  inspected implementation. Do not infer a guarantee from intent alone.
- Do not describe requested, discussed, planned, or accepted behavior as
  implemented when it is absent from the final code.
- If the prompt and implementation do not align, omit the unsupported claim from
  the comment and report the discrepancy to the user.

## Required inspection after code changes

- After every code modification, inspect all comments and source documentation in
  the changed logical block and throughout its containing function or method.
- Update or remove affected text whose description, parameters, return values,
  exceptions, units, frames, mappings, constraints, or control flow no longer
  matches the implementation. Leave unrelated comments unchanged.
- When a change alters a function's interface, externally visible behavior, or
  physical meaning, inspect materially affected comments and documentation at
  its direct call sites. Keep the review scoped to the requested change.

## Decide whether a comment is needed

- Comment intent, physical or domain meaning, invariants, constraints, safety
  assumptions, risks, units, coordinate systems, ownership, lifecycle, failure
  behavior, or a non-obvious design choice.
- Prefer clearer names and structure when they can make the code self-explanatory.
- Do not add comments that merely translate an expression or restate control flow.
- Preserve comments required by public API, documentation-generator, lint, legal,
  safety, or repository conventions.
- Whenever implementing a user's prompt requires adding a new code snippet, add
  a concise bilingual comment for that snippet in the same change. State the
  snippet's purpose or intent at the narrowest useful logical scope; do not add
  line-by-line comments that merely restate the code.
- New functions and non-trivial code blocks must include concise bilingual
  comments that summarize their purpose and overall flow. Comment at the function
  or logical-block level; line-by-line comments are not required.

## Function ordering

- When creating top-level functions in a script, place functions whose names
  begin with `_` and that are used only within that script before functions whose
  names begin with a lowercase `a`-`z` character and may be called by other
  scripts.

## Derive comment content from user prompts

- Treat the relevant user prompts as the primary source for intended purpose,
  terminology, emphasis, and desired level of detail. Treat the inspected final
  code as the required source for claims about implementation and behavior, and
  reconcile both with higher-priority repository rules.
- When the prompt describes a long sequence of actions, first synthesize those
  actions into an ordered `1.`, `2.`, `3.` list of independently meaningful
  steps. Preserve explicit user-provided numbering, order, terminology, and
  dependencies; when the prompt is unnumbered, choose step boundaries that best
  express each action's purpose or intent without inventing behavior.
- When writing the implementation, map every numbered action to one corresponding
  logical code block, in the same order. Write a concise bilingual comment
  immediately above each block that states that step's purpose or intent as
  clearly as the verified implementation allows. Include the step number when it
  helps preserve the prompt-to-code mapping. Do not label a block with a step it
  does not implement; report any action that cannot be implemented or mapped
  faithfully to the user instead.
- Roughly match the amount of wording and typical sentence length in the relevant
  user prompts. Use this as a proportional style and information-density target,
  not as a mechanical word or character count.
- Preserve details required for correctness, safety, units, frames, interfaces,
  and non-obvious constraints even when the prompt is terse. Do not expand a
  concise prompt into speculative rationale or a tutorial.
- For bilingual comments, calibrate each Chinese-English pair to the prompt's
  granularity; do not force the combined length of both languages to equal a
  single-language prompt.
- When a prompt is fragmented or loosely organized, extract the relevant facts
  and reorder them into a coherent explanation. Prefer a logical progression of
  purpose, rationale, constraints, and resulting behavior when those elements
  are present; do not invent missing elements merely to complete that sequence.
- For a result developed over multiple turns, synthesize the relevant user
  questions, clarifications, corrections, and accepted decisions with only those
  assistant answers that the final implementation verifies. User acceptance by
  itself is not evidence that a proposed behavior was implemented. Give the
  user's latest explicit correction precedence over superseded earlier wording
  only when the final code implements that correction.
- Produce one comment that describes the resulting code, not a transcript or
  editing history. Remove conversational scaffolding, repeated statements,
  unanswered questions, rejected alternatives, status updates, and unverified
  assistant suggestions.
- Do not copy secrets, personal data, or unrelated prompt content into source
  comments. If the relevant turns conflict or do not establish the intended
  meaning, preserve the ambiguity and request clarification instead of inventing
  a synthesis.

## Write the comment

- New or substantially modified comments must be bilingual: write concise Chinese
  first, followed by English.
- Describe the current behavior and rationale, not the editing history.
- Put the comment at the narrowest scope that still makes its subject unambiguous.
- Use precise project terminology and state units, frames, ordering, signs, and
  other conventions when misunderstanding them could change behavior.
- Document assumptions and boundaries concretely; avoid vague warnings such as
  "be careful" without naming the risk or invariant.
- Keep wording concise, but retain details needed to use or modify the code safely.
- Follow the surrounding language, tone, level of detail, and documentation style
  unless more specific instructions or the applicable language reference require
  a change.
- Do not translate or rewrite unrelated comments solely for stylistic consistency.
- Do not invent issue links, owners, guarantees, rationale, or historical context.

## Untranslated project terms

Treat every entry in this list as a project-specific proper term. Preserve its
exact spelling and do not translate it in Chinese or English comments:

- `DLO`
- `loop`

## Handle conflicts and uncertainty

- If Chinese and English comments conflict, inspect the implementation and
  relevant call sites to determine the code's current behavior. Do not assume
  either language or the implementation is correct from wording alone.
- Explain the conflict and recommend the specific comment or implementation
  change.
- Do not modify either conflicting comment or the implementation until the user
  explicitly approves the proposed change, even when the conflict appears to be
  an obvious translation error.
- Preserve ambiguity and report it when the intended behavior cannot be determined
  safely from available evidence.
- Follow any other repository approval requirement before changing comments whose
  resolution could alter or imply a sensitive physical, mathematical, safety, or
  public-interface meaning.

## Final review

Before finishing, verify that changed comments and source documentation:

- restate the relevant user requirement and its implemented method with correct
  logical structure;
- contain only certain claims supported by the inspected final code;
- do not present requested or discussed but unimplemented behavior as complete;
- match the resulting implementation;
- cover affected parameters, returns, exceptions, side effects, units, and
  constraints when those details matter;
- use project-defined terminology and formatting;
- do not claim validation that was not performed; and
- contain no stale instructions, copied placeholders, or speculative facts.

In the handoff:

- State which changed functions, logical blocks, and file-level overview comments
  or source-documentation blocks were checked. Identify comments that were
  updated or removed, or state that no comment changes were needed.
- Report inaccurate or conflicting comments left unchanged because they are
  outside the task scope, ambiguous, or awaiting user approval.
