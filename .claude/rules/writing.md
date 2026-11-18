# Writing rules for the report

## Clarity Rules (Orwell, supplemented by ASD-STE100)

These rules decide how each sentence in the report (`report/main.tex`) and its drafts is written.

### Main rules: George Orwell's six rules ("Politics and the English Language", 1946)

1. **No stock figures of speech.** Never use a metaphor, simile or other figure of speech you are used to seeing in print (e.g. "plays a key role", "sheds light on", "a double-edged sword", "paves the way").
2. **Short word over long word.** "use" not "utilize", "help" not "facilitate", "show" not "demonstrate", "start" not "commence".
3. **Cut every word you can.** "in order to" → "to", "due to the fact that" → "because", "it is important to note that" → cut. Cut filler qualifiers such as "essentially", "basically", "actually", "very".
4. **Active over passive.** "We moved the bins", not "The bins were moved". Passive is fine only when the actor is unknown or does not matter.
5. **Everyday word over jargon.** Use an everyday English word when one exists. **Exception:** defined technical terms stay (e.g. grip accuracy, pick zone, catch point, in-position check, Kp). Define each one the first time it is used.
6. **Break any of these rules sooner than write something awkward.** Common sense comes first.

### Supporting checks: ASD-STE100 Simplified Technical English (principles only)

Use the STE principles as measurable checks. Do **not** apply the STE approved-word dictionary, which is too restrictive for academic writing.

- **One term per concept, one meaning per term.** Once a thing has a name, always use that name (e.g. always "object", not sometimes "item" or "piece of garbage"; always "grip accuracy", not sometimes "grip error" or "precision").
- **Sentence length:** at most about 25 words for descriptive sentences. Split longer sentences.
- **One idea per sentence.**
- **Paragraph length:** aim for about 100–150 words; never more than 150 words or 6 sentences. A shorter paragraph is fine when it is complete: do not pad it.
- **One topic per paragraph.** The first sentence names the topic; the other sentences support it. Merge short paragraphs on the same topic.
- **Link the paragraphs.** The last sentence of a paragraph, or the first of the next, shows how the two connect (e.g. "So the tracker must predict where it is."). No stock links such as "Furthermore" or "In addition to this".
- **No noun clusters of more than three nouns.** Write "the error of the gripper at the grip", not "the gripper grip position error".
- **Simple tenses.** Present for what the system does and what the results show, simple past for what we did.
- **Use articles** ("the", "a") instead of dropping them for brevity.
- **No colons (":") in the report's sentences.** Split into two sentences, or use "such as", "which" or "so" instead. Before an equation, end the sentence with a full stop or a comma. Section titles, table headers and the title are exempt.
- **No references to sections in the text.** Never write "(Section~\ref{...})" or "Section II-C explains ...": the reader cannot remember what a section number said. Name the thing instead, or say in a few words what the reader needs ("which the pick sequence checks", "the stop-and-go tracker"). References to tables, figures and equations are fine.
