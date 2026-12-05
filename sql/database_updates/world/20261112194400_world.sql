-- The positions follow Capybara Paradise's map pins, which carry no height or
-- facing. The heights come from the server's terrain or navigation mesh. Where
-- another NPC stands within 30 yards, the new one faces the nearest, leaving
-- out critters, elites, and training dummies.
DELETE FROM `creature`
WHERE `guid` IN (2597333, 2596163, 2584161);

INSERT INTO `creature`
(
    `guid`,
    `id`,
    `id2`,
    `id3`,
    `id4`,
    `map`,
    `position_x`,
    `position_y`,
    `position_z`,
    `orientation`,
    `spawntimesecsmin`,
    `spawntimesecsmax`,
    `wander_distance`,
    `health_percent`,
    `mana_percent`,
    `movement_type`,
    `spawn_flags`,
    `visibility_mod`
)
VALUES
(2597333, 63188, 0, 0, 0, 230, 1157.58, -180.03, -74.92, 5.32, 300, 300, 0, 100, 100, 0, 0, 0),
(2596163, 63102, 0, 0, 0, 1, 10117.75, -66.79, 7.77, 0.00, 300, 300, 0, 100, 100, 0, 0, 0),
(2584161, 62209, 0, 0, 0, 0, -11175.16, -1846.83, 74.03, 0.00, 300, 300, 0, 100, 100, 0, 0, 0);
