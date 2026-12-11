# Repository Guidelines

## Project Structure & Module Organization

This directory contains the Keil project configuration. Open `BH-F103.uvprojx` to build the STM32F103RC target. Application headers and sources live one level up in `../Core/Inc` and `../Core/Src`; CMSIS and the STM32F10x Standard Peripheral Library are in `../Libraries`, with startup and interrupt support under `../User`. Host-side logic tests are in `../tests`. `Objects/` and `Listings/` contain generated Keil outputs.

## Build, Test, and Development Commands

- In Keil µVision, open `BH-F103.uvprojx` and use **Project > Build Target** (or F7) to compile and link the firmware.
- From `../tests`, run `make` to compile and execute the host logic tests with GCC. The test build uses C99 and treats warnings as errors.
- Run `make clean` from `../tests` to remove its generated `build/` directory. Keil output is regenerated under `Objects/` and `Listings/`.

## Coding Style & Naming Conventions

Follow the existing C style: four-space indentation, braces on their own lines, `snake_case` for functions and variables, and uppercase names for macros. Keep hardware-specific register access in the board-support layer and expose module interfaces through matching `.h` files in `../Core/Inc`. Add new source files to `BH-F103.uvprojx` so Keil includes them in the target.

## Testing Guidelines

Add host-runnable behavior tests under `../tests` and include them in its `Makefile`. Use descriptive `test_*.c` names, such as `test_logic.c`. Run `make` after changes to control logic. Hardware behavior still requires a Keil build and validation on the target board.

## Commit & Pull Request Guidelines

This checkout has no accessible Git history, so no commit-message convention could be confirmed. Use a short imperative summary, for example `Fix line-loss recovery timing`. Pull requests should describe behavior changes, list the build and test commands run, and note any hardware validation and board configuration affected.
