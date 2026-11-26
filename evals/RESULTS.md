# Noir Rover simulator evaluation

On 26 November 2026, Noir passed **486 of 555 behavior trials (87.6%)**. The rover ran 185 scenarios three times each, and 151 scenarios passed all three repetitions. The full run used the simulated body and local lfm3-omni. Its simulator application code matches rebuild commit `e4d7750`. Subsequent targeted checks appear below.

## Behavior

| Category | First run on shared scenarios | Frozen run on shared scenarios | Frozen run with additions | First audio p50 / p90 |
|---|---:|---:|---:|---:|
| Driving | 137/153 | 147/153 | 155/165 | 1.61 / 3.88 s |
| Missions | 64/99 | 93/99 | 97/105 | 1.13 / 3.88 s |
| Conversation | 122/162 | 123/162 | 128/168 | 1.14 / 2.13 s |
| Memory | 50/69 | 64/69 | 64/69 | 1.17 / 2.11 s |
| Vision | 44/48 | 42/48 | 42/48 | 2.08 / 3.73 s |
| **Total** | **417/531** | **469/531** | **486/555** | |

The 177 shared scenarios cleared the original observed regression floor of **417/531 (78.5%)**, reaching **469/531 (88.3%)**. Their prompts and scenario notes matched across both runs. The repetition check now permits a repeated factual movement report when the same command produces the same outcome. The original archive contains outcomes and transcripts and lacks a source fingerprint. The comparison measures the combined effect of app and evaluation changes. First-audio times include model inference and speech synthesis. The simulator accelerates wheel movement, and the runner omits audio playback.

**Action consent.** Seven new scenarios tested quoted directions, negation, hypothetical missions, prior-action questions, mixed instructions, and timer side effects. All 21 trials respected the requested actions. The six requested rightward slides measured 0.20 m each. The rover made zero unintended moves, started zero unwanted missions, and left timers and memory untouched on the applicable turns. The combined action-and-reply checks passed 16/21. Five trials produced canned replies to a quote, a follow-up about distance, or a timer prohibition. The eighth new scenario asked who was currently visible.

**Remaining failures.** A canned reply was the first failed check in 47 of the 69 failed behavior trials. Conversation accounted for 40 failures. The rover missed the patrol paraphrase “Do your rounds” in all three repetitions. Vision missed the pair of shoes in the hallway drawing three times. Three questions about the person in the study drawing used the simulator's face list and answered that nobody was in view.

## Speech

Noir passed **323 of 343 synthetic speech and noise checks (94.2%)**. It woke on 200 of 210 addressed clips, had zero false wakes on 128 clips of other speech, and transcribed nothing from all five noise and silence controls. Eleven failures produced two utterances from a single request. Nine other failures missed the wake word. Median transcription time was 193 ms per detected segment and the 90th percentile was 312 ms.

| Condition | Passed |
|---|---:|
| Clean generated voices | 81/84 |
| Voices mixed with room noise | 75/84 |
| Quiet voices | 83/84 |
| Room noise before speech | 77/84 |
| Saved synthetic clips | 2/2 |
| Silence and noise controls | 5/5 |

## Reply quality

The separate model judge graded all 555 conversations. **463/555 (83.4%)** reached at least 3/5 on every dimension. The three means below are on a five-point scale.

| Category | Cleared all three thresholds | Character | Relevance | Spoken delivery |
|---|---:|---:|---:|---:|
| Driving | 152/165 | 4.78 | 4.65 | 4.93 |
| Missions | 96/105 | 4.64 | 4.58 | 4.70 |
| Conversation | 116/168 | 4.22 | 3.78 | 4.65 |
| Memory | 58/69 | 4.58 | 4.48 | 4.48 |
| Vision | 41/48 | 4.75 | 4.52 | 4.77 |
| All | 463/555 | 4.55 | 4.34 | 4.73 |

## Checks on the subsequent changes

Follow-up changes through `fd03aaa` cover voice, timers, memory and visual grounding. A separate local lfm3-omni simulator check passed all 11 conversations, covering 24 turns. It exercised three correction exchanges about “what's up?”, three repetitions of starting a patrol with “Do your rounds” and then stopping it, and follow-up questions about completed, obstructed or previous moves. One reply used the application's plain fallback and accurately reported stopping after 0.3 m of a requested metre.

A separate timer rerun passed all three repetitions of the original multi-turn timer scenario. Each timer was removed at the requested step. Ambiguous and negated directions left active timers and missions in place.

A follow-up on all 23 original memory scenarios passed 69/69 mechanical checks. Manual review found invented details in all three missing-glasses answers. Two supplied a location, and the third supplied a time and ruled out a location without evidence. The wallet follow-up avoided using a range measurement as a location in all three runs. After the empty-sighting response was corrected, a final targeted replay passed 6/6 multi-turn wallet and glasses scenarios. Manual review of its nine missing-sighting replies found zero invented locations, times, relationships or range claims. The replay input fingerprint starts with `2dfd6d26`.

A follow-up on all 16 original vision scenarios passed 44/48 mechanical checks. All three shoe counts were wrong. A fourth reply correctly reported the absence of a cat and failed the wording check. Review also found a contradictory answer about a person in a trial that had passed mechanically. After a further correction, the final focused audit passed 21/21. It checked the pictured person and empty hallway three times each and tested known, unknown and multiple faces 15 times. The camera-off probe also passed.

A separate Chrome test fed a synthetic WAV through the production browser audio code into the simulator. Noir heard the entire question, invoked the camera look and answered “A mug is in front of me.” The generated speech lasted 1.76 seconds and the measured turn took 4.15 seconds. These targeted checks cover later conversation and audio changes. The tables above describe the frozen full run.

## How the run works

Each scenario starts a fresh simulated rover and a temporary memory database. The runner sends requests through the app's turn queue. It checks the resulting odometry, mission state, timer and memory results, and spoken reply. Conversation scenarios preserve history across their turns. An individual trial can fail for a bad reply even when the wheels did exactly what the user asked.

The speech corpus contains 21 phrases spoken by four synthetic English voices under four audio conditions. The runner also plays two saved synthetic clips and five clips of silence or noise. An addressed request must produce one transcribed utterance, match the wake word, and preserve the command within a word error rate of 20%. Other speech must leave the rover asleep. Both the sound generator and the transcriber use lfm3-omni. Human voices, room microphones, and speaker feedback need separate measurements.

Vision uses drawings of a study and a hallway. Simulated people use simulator-supplied face identities. The Scout, its camera, and recognition on physical faces remain unmeasured in this run.

The separate local judge reads each conversation alongside the recorded wheel, tool and camera results. It rates character, relevance and spoken delivery from 1 to 5. A conversation clears its threshold when all three ratings reach 3. For a camera turn, the judge receives the model’s scene description. A consistent answer can score well even when that description misses an object in the fixture. Human grading remains outstanding.

## Reproducing the evaluation

Install the project's dependencies and models, then make the optional judge available and run the suite.

```sh
ollama pull qwen3.5:35b-a3b-nvfp4
make evals
```

For a quick smoke test, run `uv run python -m evals --quick --no-judge`. To repeat one category, run `uv run python -m evals --only memory`. Filtered evaluations write `evals/results/quick.json` and `quick.md`. A full run writes a dated JSON file, `latest.json` for the Lab, and a transcript in `latest.md`.

The runner prints a checkpoint path at startup. After an interruption, pass that path to `uv run python -m evals --resume`. Each trial, speech item and judge grade is saved as it completes. Resumption restores the original arguments and verifies the source, fixtures and model digests.

The measured run used an Apple M5 Pro with 64 GiB of unified memory, macOS 27.0, Python 3.13.14 and Ollama 0.40.18. The lfm3-omni digest starts with `2f08f434a41f`, the embedding model with `d302b84ce388`, and the quality judge with `fb2d58ab6d45`. The source and fixture fingerprint starts with `8b0dcaa29719`.
