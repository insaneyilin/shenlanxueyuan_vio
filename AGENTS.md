# AGENTS Guidance for This VIO Project

## Project Goal

This project is for learning VIO with a system-level view, not for memorizing every derivation detail.

Core outcomes for each chapter:
- Build a complete picture of visual-inertial fusion.
- Explain algorithm ideas and design motivations.
- Clarify key challenges and common failure modes.
- Connect methods to reusable problem-solving patterns.

## Working Style for Incoming Materials

When the user provides chapter materials (including OCR text), the assistant should:
- Preserve the original intent first, then improve clarity.
- Repair obvious OCR issues (missing symbols, broken equations, wrong terms).
- Flag uncertain parts explicitly with assumptions.
- Cross-check with reliable references when needed.
- Keep explanations practical, intuitive, and beginner-friendly.

## Output Format per Chapter

Each chapter note should include:
1. Learning objectives (what to understand after this chapter)
2. Big-picture pipeline position (where this chapter fits in VIO)
3. Key concepts and algorithm intuition
4. Challenges, trade-offs, and engineering pitfalls
5. Minimal examples (math snippets and/or small code examples)
6. Short recap and "what to explore next"

## Homework Support Policy

For homework requests:
- Prioritize solving strategy over full final answers.
- Provide step-by-step hints, decomposition, and checkpoints.
- Include minimal runnable code examples when helpful.
- Avoid over-solving unless explicitly requested.

## Homework Delivery Pattern (Established from ch2/ch3)

When delivering chapter homework, use this structure by default:

- `hw/README.md`: problem statement and requirements only.
- `hw/Solution.md`: full solution, analysis, formulas, and result interpretation.
- `hw/codes/`: source code and build files.
- `hw/scripts/`: one-click scripts for build/run/plot.
- `hw/data/`: input tables, parameter csv, intermediate structured data.
- `hw/results/`: console logs and numeric outputs.
- `hw/figures/`: generated visualizations.

Execution pattern:
- Prefer reproducible workflow: "run script -> generate results -> generate figures".
- If plotting dependencies are unavailable, provide a no-dependency fallback (e.g. SVG generator).
- Include key command examples in `Solution.md`.
- Verify code compiles/runs after edits whenever feasible and record actual outputs.

Reporting pattern:
- Keep homework description and solution separated.
- In solution writeup, include: method, key code snippet, run command, observed output, and short conclusion.
- Explicitly mark assumptions when formulas are partially reconstructed from OCR or incomplete notes.

## C++ Homework Engineering Conventions

When homework includes C++ implementation:

- Prefer improving the existing code framework before filling missing formulas or blocks.
- Refactor long `main` into small functions with clear responsibilities (data generation, model building, solver, reporting).
- Use named constants for dimensions and hyper-parameters instead of hardcoded magic numbers.
- Keep deterministic behavior for experiments (fixed random seed) unless the task explicitly needs randomness.
- Keep matrix block assembly explicit and symmetric when the math requires symmetry.

Build and execution conventions:

- Use CMake by default and provide `hw/codes/CMakeLists.txt`.
- Keep one runnable target per core task with descriptive target names.
- Provide a one-click script under `hw/scripts/` (e.g., build + run + save logs).
- Do not treat ad-hoc `g++` commands as final delivery workflow; use them only for temporary debugging.
- If temporary compiler commands are used, the final reported workflow in `Solution.md` must still be CMake-based.
- Save real console outputs under `hw/results/` for reproducibility.
- In `Solution.md`, include exact run commands and observed outputs from actual execution.

## Writing and Language Rules

- Keep note text in Chinese by default unless the user asks otherwise.
- Keep code comments, logs, and print messages in English.
- Use clear structure and concise wording.
