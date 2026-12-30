// version.h - the program's version number, and where its source
//             code is kept
//
// This is the ONE place the version is written down. It is shown
// at the top of the web page's About tab and in the first line the
// console prints, so you can always tell which program a board is
// running.
//
// The file is checked in with the rest of the code: change the
// number in the same commit as the change it describes.
//
// The three numbers mean:
//   first  - goes up for a change that needs action from the user,
//            such as stored settings that can no longer be read
//   second - goes up when a feature is added
//   third  - goes up for a fix that adds nothing new
// When one number goes up, the ones after it go back to 0.
#ifndef VERSION_H
#define VERSION_H

// Text, in quotes, so it can be joined straight on to other text:
//     print("version " VERSION "\r\n");
#define VERSION  "1.0.1"

// Where the source code of this program is kept: its repository
// on GitHub. The About tab shows this address as a link, so anyone
// looking at a board's web page can find the code that runs on it.
// Text in quotes again, for the same reason as above.
#define REPO_URL  "https://github.com/shmorgan/PixelBurner_stm32"

#endif
