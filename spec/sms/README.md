# halos-sms

Short messages of 3GPP TS 23.040 with the alphabets of TS 23.038, without allocation. A modem hands them over and takes them as these units, for example through QMI WMS.

- `Message::parse` reads a delivered message, a stored one of ours, or a status report, each with the address of the service centre in front. Trailing filler, as in the records of a card, is ignored.
- `Text::letters` gives the text in seven bits or UTF-16. `Text::part` says which piece of a longer message it is. The caller puts pieces together.
- `submit` writes one message in the smallest alphabet that has all of its letters, and `size` says before that whether it fits.

The sender chooses all of it, the name in place of the number included. `Debug` shows neither numbers nor text. Compressed text, 8-bit data and national shift tables are `Alphabet::Other` and have no letters. Writing a message in several pieces, asking for a report, commands and CDMA messages are not covered.

## Verification

The tests cover published example units, pieces, names, reports, limits, a round trip of random texts and arbitrary input.
