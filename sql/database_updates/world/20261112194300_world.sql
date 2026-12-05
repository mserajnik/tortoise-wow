-- The positions and the equipment follow Capybara Paradise, whose map pins
-- carry no height or facing. The heights come from the server's terrain or
-- navigation mesh. Where another NPC stands within 30 yards, the new one faces
-- the nearest, leaving out critters, elites, and training dummies.
DELETE FROM `creature`
WHERE `guid` IN
(
    2590699, 2591348, 2591420, 2591481, 2593033, 2595996, 2597374, 2597823,
    2597826, 2589646, 2589647, 2597680
);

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
(2590699, 62638, 0, 0, 0, 0, -954.13, -3526.35, 56.94, 0.45, 300, 300, 0, 100, 100, 0, 0, 0),
(2591348, 62700, 0, 0, 0, 1, -7842.56, -2088.86, -272.94, 1.50, 300, 300, 0, 100, 100, 0, 0, 0),
(2591420, 62708, 0, 0, 0, 0, -14375.12, 400.26, 7.07, 0.17, 300, 300, 0, 100, 100, 0, 0, 0),
(2591481, 62719, 0, 0, 0, 1, -3857.53, -4438.95, 10.31, 5.52, 300, 300, 0, 100, 100, 0, 0, 0),
(2593033, 62797, 0, 0, 0, 0, -1468.69, -2617.35, 48.82, 4.80, 300, 300, 0, 100, 100, 0, 0, 0),
(2595996, 63099, 0, 0, 0, 1, -2304.97, -455.58, -5.24, 2.26, 300, 300, 0, 100, 100, 0, 0, 0),
(2597374, 63196, 0, 0, 0, 0, -6049.99, 395.01, 399.84, 5.01, 300, 300, 0, 100, 100, 0, 0, 0),
(2597823, 63209, 0, 0, 0, 0, -9498.92, 61.70, 56.47, 1.34, 300, 300, 0, 100, 100, 0, 0, 0),
(2597826, 63210, 0, 0, 0, 1, -2166.26, -397.53, -3.95, 0.54, 300, 300, 0, 100, 100, 0, 0, 0),
(2589646, 62511, 0, 0, 0, 1, 7936.96, -2638.14, 492.80, 6.24, 300, 300, 0, 100, 100, 0, 0, 0),
(2589647, 62512, 0, 0, 0, 1, 7891.08, -2552.73, 484.65, 3.35, 300, 300, 0, 100, 100, 0, 0, 0),
(2597680, 63199, 0, 0, 0, 1, -2450.88, -628.72, -2.08, 0.00, 300, 300, 0, 100, 100, 0, 0, 0);

DELETE FROM `creature_equip_template`
WHERE `entry` IN (62638, 62700, 62708, 63196, 63199);

INSERT INTO `creature_equip_template`
(
    `entry`,
    `equipentry1`,
    `equipentry2`,
    `equipentry3`
)
VALUES
(62638, 20647, 3694, 0),
(62700, 55495, 0, 0),
(62708, 12743, 0, 0),
(63196, 15243, 0, 0),
(63199, 5289, 0, 0);
