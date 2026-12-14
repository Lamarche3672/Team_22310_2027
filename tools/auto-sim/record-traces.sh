#!/bin/sh
# Re-records traces/*.json from the current RedAllianceStrong code.
# Build the app first (Android Studio: Build > Make Project), then from the project root:
#   sh tools/auto-sim/record-traces.sh
set -e
JAVA_HOME="${JAVA_HOME:-/Applications/Android Studio.app/Contents/jbr/Contents/Home}"
G="$HOME/.gradle/caches"
jar() { find "$G" -path "$1" 2>/dev/null | head -1; }
CP="TeamCode/build/intermediates/javac/debug/compileDebugJavaWithJavac/classes"
CP="$CP:$(jar '*transformed/RobotCore-12.0.0/jars/classes.jar')"
CP="$CP:$(jar '*transformed/Hardware-12.0.0/jars/classes.jar')"
CP="$CP:$(jar '*transformed/revhub-3.0.1/jars/classes.jar')"
CP="$CP:$(jar '*transformed/pedro-1.1.1/jars/classes.jar')"
CP="$CP:$(jar '*com.pedropathing/core/3.0.1/*/core-3.0.1.jar')"
CP="$CP:$(jar '*com.pedropathing.ivy/core/1.1.1/*/core-1.1.1.jar')"
CP="$CP:$(ls -d "$HOME"/Library/Android/sdk/platforms/android-*/android.jar | head -1)"
OUT="$(mktemp -d "${TMPDIR:-/tmp}/auto-sim.XXXXXX")"
"$JAVA_HOME/bin/javac" -cp "$CP" -d "$OUT" tools/auto-sim/Sim.java
for scenario in normal wall deadflywheel capped crawl frozen sticky blue weak blueweak friction frictionsag blips gap frictionblips bluefriction lost lostearly; do
  "$JAVA_HOME/bin/java" -cp "$OUT:$CP" Sim "$scenario" "tools/auto-sim/traces/$scenario.json" > /dev/null &
done
wait
echo "Recorded: $(ls tools/auto-sim/traces)"
