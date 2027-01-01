# Contributing

Contributions are welcome, from a typo fix to a new feature. Everything in this repository is in English: code, comments, documentation, commits and issues.

## Ways to help

- Report a bug or suggest a feature in an [issue](https://github.com/XandGVaz/lorawan-esp32-sx1276/issues).
- Fix a bug or improve the documentation.
- Add an example.
- Test the library on another ESP32 board with an SX1276 and share the pins.

For a large change, open an issue first, so that we can agree on the approach before you write the code.

## Direct commits to `main` are blocked

A repository rule rejects every push to `main`, including the ones from the maintainer. All changes go through a pull request:

1. Fork the repository.
2. Create a branch from `main`: `git switch -c fix/short-description`.
3. Make the change, with one subject per commit.
4. Build the examples and the documentation (see below).
5. Open a pull request to `main` and fill in the template.

A pull request can be merged when the `Examples` and `Documentation` checks pass and every review conversation is resolved. `Examples` passes only if all these builds pass:

| Check | Builds |
| --- | --- |
| `Arduino (PlatformIO)` | All the Arduino examples |
| `ESP-IDF (PlatformIO)` | `examples/espidf_otaa` |
| `ESP-IDF v5.2.1 (idf.py)` and `ESP-IDF v5.5 (idf.py)` | `examples/idf_component` |

## Checks before the pull request

```bash
pio run -d examples                      # builds all the Arduino examples
pio run -d examples/espidf_otaa          # builds the ESP-IDF example of PlatformIO
idf.py -C examples/idf_component build   # builds the native ESP-IDF example
doxygen                                  # generates doxygen/html; warnings are errors
```

The figures of `docs/architecture.md` are written in TikZ, in `docs/figures`. After changing one, run `docs/figures/build.sh` to build its SVG in `docs/images`.

If the change affects the radio, the join, the RX windows or the deep sleep, test it on a board too. The automatic checks only compile the code. Say in the pull request which board and network server you used, or that you could not test.

## Commits

Use [Conventional Commits](https://www.conventionalcommits.org/):

```text
fix: keep the ADR power after deep sleep
feat: add the battery level to the device status
docs: explain the sub-band numbering
```

## Code

- Follow the style of the file you are editing.
- Document every new method in the header with Doxygen.
- Take the LMIC mutex in every method that reads or changes LMIC.
- Put the code that depends on the framework behind `LORAWAN_FRAMEWORK_ARDUINO` or `LORAWAN_FRAMEWORK_ESPIDF`, and keep the rest free of Arduino functions.
- In the asynchronous mode, only the radio task may run LMIC: a new public method must send a command or read a published value when `isDelegated()` is true.
- If you add a compile-time setting, add it to `include/config.h`, `Kconfig` and `CMakeLists.txt` too.
- If you add a setting, put it in the correct table of `CONFIGURATION.md`: compile time or run time.

## Scope

The library targets the ESP32, the SX1276 and AU915. Support for another region or radio is possible, but open an issue first: it affects the sub-bands, RX2, the dwell time and the data rates.

## Keys

Never include real EUIs, AppKeys or session keys in code, logs or issues.

## License

By contributing, you agree that your contribution is licensed under the [MIT License](https://github.com/XandGVaz/lorawan-esp32-sx1276/blob/main/LICENSE).
