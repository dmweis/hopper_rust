# Task: remove the deprecated Azure TTS feature from hopper_rust, routing everything to ElevenLabs

Repo: `dmweis/hopper_rust` (Rust, hexapod robot). Work on a new branch off `dmw/2026-updates`
(PR #5), not `main`. Open a PR against `dmw/2026-updates`. Don't merge it.

Azure text-to-speech (via the `azure_tts` git crate) is deprecated and its key is disabled.
ElevenLabs is now the only TTS provider: voice Jessica (`cgSgspJ2msm6clMCkdW9`), model `eleven_v3`
for REST TTS and `eleven_flash_v2_5` for the websocket stream (see `src/speech/eleven_labs_client.rs`
and `DEFAULT_ELEVEN_LABS_VOICE_NAME` in `src/speech/speech_service.rs`).

## Requirements: backwards compatible

Nothing outside the binary should break. Existing configs, zenoh topics and OpenAI function schemas
must keep working.

1. **Config**: `tts_service_config.azure_api_key` (`src/configuration.rs`, `config/settings.yaml`)
   must stay **accepted but ignored**. Make it optional (`#[serde(default)]`) so old configs with
   the key and new configs without it both load. Log a one-time deprecation `warn!` if it's non-empty.
   Remove it from `config/settings.yaml` (the packaged default).
2. **Zenoh topic `hopper/command/speech/say`** (`src/zenoh_remotes/speech_controller.rs`) currently
   calls `say_azure`. Keep the topic and route it to ElevenLabs with the default voice.
3. **OpenAI `VoiceProvider::Basic`** (`src/openai/functions.rs`, `src/openai/mod.rs`) is part of the
   function schema the LLM sees. Keep the variant so existing prompts/function calls still
   deserialize, update its doc comment (it says "Microsoft Azure voice"), and route it to ElevenLabs
   (non-streamed, like `Expensive`).
4. **`SpeechService` API**: keep `say_azure(text)` and `say_azure_with_style(text, style)` as thin
   `#[deprecated]` wrappers that call ElevenLabs. Keep `AzureVoiceStyle` (exported from
   `src/speech/mod.rs`) so callers compile. If you want styles to have an effect, ElevenLabs
   `eleven_v3` supports inline audio tags (e.g. `[cheerful]`, `[sad]`, `[angry]`). Verify the exact
   supported tags against current ElevenLabs docs before using any, otherwise ignore the style. Keep
   `src/speech/fake_speech_service.rs` matching the real API.
5. **Remove Azure code**: the `azure_speech_client`, `azure_voice`, `azure_audio_format` fields,
   `say_azure_with_voice`, `hash_azure_tts`, the `azure_tts` dependency in `Cargo.toml` (and from the
   `audio` feature), and `HopperError::TtsError(azure_tts::TtsError)` in `src/error.rs` (replace or
   remove as appropriate). `SpeechService::new` and `src/bin/hopper.rs` should no longer take an
   Azure key.

## Gotcha: don't invalidate the ElevenLabs audio cache

`hash_eleven_labs_tts` in `speech_service.rs` mixes `AZURE_FORMAT_VERSION` (value `3`) into its
cache key. If you delete that constant, keep hashing the same bytes (rename it to something like
`CACHE_FORMAT_VERSION` with the same value `3`), so existing cached ElevenLabs audio stays valid. Add
a unit test that pins the current key for a known input, so this can't change silently.

## Verification

- `cargo build` and `cargo test` with default features (that's what CI runs), plus
  `cargo clippy --all-targets --all-features`. No new warnings.
- `grep -rni azure src Cargo.toml config` should only show the deprecated, ignored config field,
  the deprecated wrapper functions, `AzureVoiceStyle`, and doc comments explaining the deprecation.
- Add tests: config with and without `azure_api_key` both deserialize, and `VoiceProvider::Basic`
  still deserializes from its existing serialized form.
- Only run `rustfmt` on files you changed. `cargo fmt --all` currently fails on unrelated trailing
  whitespace and reformats unrelated files.

## Don'ts

- **Don't deploy to or restart the robot** (`hopper` on Tailscale). It's a physical hexapod, and a
  restart while it's standing can make it fall. Building the `.deb` with `make build-docker` is fine.
- Don't touch the zenoh 0.11 → 1.x upgrade (separate PR `dmw/zenoh-upgrade`). Keep this change
  independent of it, but mention in the PR description that the two will conflict in
  `speech_service.rs`/`openai` and which side should be rebased.
- Don't change the ElevenLabs voice, models or keys.

In the PR description, list each backwards-compat point above and how it's handled.
