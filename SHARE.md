# Sharing

Suggested caption (two sentences):

> I put a simulated Booster T1 in a browser page where you can shove it yourself: the walking policy is MuJoCo Playground's released checkpoint and the robot model is from MuJoCo Menagerie, both unmodified, and I added the push controls and a readout. In my desktop tests the policy stayed up in at least half of trials for torso pushes up to 0.6 m/s but for pushes through the centre of mass up to 1.4 m/s (the kind it was trained on), and the page lets you feel that gap; it is simulation only and says nothing about the physical robot.

Attach `media/demo.gif` (13 s: a 0.8 m/s push through the centre of mass that the policy survives, then the same push on the torso, where it falls) or `media/demo.webm`. Stills: `media/1_walking.png`, `media/2_push_through_centre_of_mass.png`, `media/3_push_on_torso.png`.

Before posting:

- The page is not online yet. Publish it first (GitHub Pages from the `main` branch root works) and put the link in the post.
- Keep the credit to the MuJoCo Playground authors and MuJoCo Menagerie in the post itself, not only on the page. Tagging them is your call; the page claims no affiliation or endorsement.
- Numbers in the caption come from `assets/t1/measured.json` (40 trials per push size, walking at a commanded 0.5 m/s, desktop MuJoCo 4.1.0). If you change the caption, do not round 0.6 and 1.4 into a ratio or call the policy weak: the torso push is outside what it was trained on.
