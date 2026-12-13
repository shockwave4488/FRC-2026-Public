"""
This program is intended to check for unsafe function calls that should not be used in Shockwave's codebase
it is designed to let a CI build reject it - thus reducing the amount of time spent peer reviewing code.

It can be run manually or via a local git hook to run it for you. It will always be run on GitHub Actions
upon every check in.

Note, this needs to be updated - our codebase no longer uses the same terminology.
"""

import re
import sys
import os
import fnmatch

unsafeFunctionCallThreshold = 3
potentiallyUnsafeFunctions = ["resetAll", "resetEncoders", "resetAngle"]

unsafeFunctionCall = re.compile('(' + str.join("|", potentiallyUnsafeFunctions) + ')\\(')
filesToCheck = []
badCodeFound = []


def find_java_files(pattern, path):
    result = []
    for root, dirs, files in os.walk(path):
        for name in files:
            if fnmatch.fnmatch(name, pattern):
                result.append(os.path.join(root, name))
    return result


def search_file(paths):
    for path in paths:
        try:
            unsafe = unsafeFunctionCall.search(open(path).read())
            if unsafe is not None:
                badCodeFound.append([[unsafe][0], [path]])
        except UnicodeDecodeError:
            print("Invalid character(s) in file " + str(path) + ", skipping...")


if __name__ == '__main__':
    res = find_java_files('*.java', os.getcwd())
    print("Checking " + str(len(res)) + " java files...")
    search_file(res)
    count = 0
    if len(badCodeFound) > unsafeFunctionCallThreshold:
        for badStuff in badCodeFound:
            print(badStuff)
        sys.exit(-1)
    else:
        sys.exit(0)
