package org.firstinspires.ftc.teamcode;

import org.junit.jupiter.api.Test;
import org.ngicollective.ftcsim.camera.FieldTag;
import org.ngicollective.ftcsim.camera.GameElement;
import org.ngicollective.ftcsim.camera.SimulatedScene;
import org.ngicollective.ftcsim.camera.TagCluster;
import org.ngicollective.ftcsim.season.BioBuzzField;
import org.ngicollective.ftcsim.season.BioBuzzScenario;
import org.ngicollective.ftcsim.season.BioBuzzScore;
import org.ngicollective.ftcsim.sim.SimConfigFiles;

import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.Collections;
import java.util.List;
import java.util.stream.Collectors;
import java.util.stream.Stream;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

/**
 * That the committed scenarios load and describe what their names claim.
 *
 * <p>A scenario is data, and data that nothing parses until an emulator boots is data that rots.
 * These load the real files, so a typo in a ball's kind or a malformed brace fails here in
 * milliseconds instead of on a device four minutes later. How the loader refuses a bad file is
 * ftc-sim's to test.</p>
 */
class ScenarioFilesTest {

    @Test
    void everyCommittedScenarioStillLoads() throws IOException {
        List<String> names;
        try (Stream<Path> files = Files.list(SimConfigFiles.scenarioDirectory())) {
            names = files.map(file -> file.getFileName().toString())
                    .filter(name -> name.endsWith(".json"))
                    .map(name -> name.replace(".json", ""))
                    .collect(Collectors.toList());
        }
        assertFalse(names.isEmpty(), "expected the committed scenarios");
        for (String name : names) {
            assertFalse(BioBuzzScenario.named(name).name().isEmpty(), name + " should name itself");
        }
    }

    @Test
    void tippingBothHivesBackSwapsEveryCellsHeight() {
        // The point of that scenario: the arrangement the CAD did not capture.
        double officialRedAudience = heightOf(BioBuzzField.official(), BioBuzzField.RED_AUDIENCE);
        double tippedRedAudience = heightOf(
                BioBuzzScenario.named("hives-tipped-back").scene(), BioBuzzField.RED_AUDIENCE);

        assertTrue(tippedRedAudience < officialRedAudience,
                "tipped back, the red audience CELL should now be the low one: "
                        + tippedRedAudience + " vs " + officialRedAudience);
    }

    @Test
    void thePracticeScenarioPlacesBallsOfEachKind() {
        int pollen = 0;
        int nectar = 0;
        for (GameElement element : BioBuzzScenario.named("practice-balls").elements()) {
            if ("POLLEN".equals(element.name())) {
                pollen++;
            } else {
                nectar++;
            }
        }
        assertEquals(3, pollen);
        assertEquals(3, nectar);
    }

    @Test
    void theMatchStagingScenarioScoresSixAllianceEach() {
        // What the manual sets up before a match starts (§10.3.1: three NECTAR in each
        // upward-facing CELL), and therefore the score a field nobody has touched already shows.
        // This is the one scenario whose elements are not on the tiles, so it is also the check
        // that a CELL-staged ball lands in the CELL: the six are placed from the CELL's own
        // geometry, and the score is computed by containment against that same geometry, so a ball
        // put a few inches out would score nothing.
        BioBuzzScenario staging = BioBuzzScenario.named("match-staging");
        SimulatedScene scene = staging.scene();

        BioBuzzScore score = BioBuzzScore.of(scene.scoringVolumes(), scene.elements(),
                Collections.<String, Integer>emptyMap());

        assertEquals(6, score.redPoints(), score.toString());
        assertEquals(6, score.bluePoints(), score.toString());
        assertEquals(3, score.cell(BioBuzzField.RED_AUDIENCE).holding().size());
    }

    private static double heightOf(SimulatedScene scene, String clusterName) {
        for (TagCluster cluster : scene.clusters()) {
            if (cluster.name().equals(clusterName)) {
                List<FieldTag> tags = cluster.tags();
                return tags.get(0).pose().position().z();
            }
        }
        throw new AssertionError("no cluster named " + clusterName);
    }
}
