# Open Sourcing Code #

Prior to every build season, we must open source our code to ensure that is
publicly accessible to the community so that we may re-use the source code in
the following years.

Open Sourcing our source code has become a much simpler process due to code
review. We don't have to worry about anything inappropriate making it's way
into a comment or code.

When open sourcing our code, we only have to open-source the robot code we reuse year-to-year.
The main thing that we don't like to publish is the .git/ folder which contains all
of the git commit history. This file is always in the very top level of the
repository, so as long as we are just copying the source directory, we won't
have any of the old git history.

Someone (usually Brice) will make an empty repository with a readme and license file pre-prepared. Once this has been made, follow the below instructions.

```bash
# starting from just above the the FRC-Robot directory, where 20XX is the season we are releasing the code from
$ git clone https://github.com/shockwave4488/FRC-Robot-20XX.git
$ cd FRC-Robot
$ git checkout master
$ git pull
 # Warning! This next line will remove everything not tracked by git (ALL build artifacts, etc.)
 # Do this from a fresh clone of the repo if you want to keep anything.
$ git clean -xf .
$ cd ..
$ cp -r FRC-Robot/Robot FRC-Robot-20XX
$ cd FRC-Robot-20XX
$ git checkout -b code-release
$ git commit -am "Our 20XX source code for the robot <insert robot name>"
$ git push --set-upstream origin code-release
# Then, make a pull request for this branch into main
```

If any code used comes from 3rd party sources (for example, another FRC team)
or uses their code in part, be sure to include their open source license
file or copyright statement in ours. For an example, see the FRC-2018-Public repository, which contains code
from team 254. <https://opensource.org/faq> contains more useful info about
open source software.

And now share that URL with Chief Delphi, either as a white paper, or a post
with the rest of the CAD and other material we are sharing.
