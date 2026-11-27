# AGENTS.md

## Language

All code and comments must be written in English. This includes identifiers,
docstrings, commit messages, log and error messages, and test names.

## Configuration reference

`conf.yml.example` is the user-facing reference for the config file: it lists every key
with its default value. Keep it in sync with the code. Whenever a config key is added,
removed or renamed, or a default, allowed value or meaning changes, update
`conf.yml.example` in the same commit, together with the config table in `README.md`.
The test `example_config_shows_the_defaults` in `tests/test_config.c` checks the values;
extend it when a key is added.

The same applies to the `--help` text in `src/cli.c`: it explains every config key and every
command-line option. Update it in the same commit as `conf.yml.example` when a key or its
default changes, and whenever a command-line option is added, removed or changed. The test
`help_lists_every_key_of_the_example_config` in `tests/test_cli.c` checks that the two list
the same keys and defaults.
