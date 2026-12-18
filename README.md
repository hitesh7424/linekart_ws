# Robo

A ROS 2 Lyrical workspace for the Robo mobile robot, its Gazebo room simulation and browser dashboard. Maintained by @hitesh.

## Handoff for Gemini or another coding assistant

> Read `AGENTS.md` and this README first. Check `git status --short` and the files relevant to the new request. Continue from the current workspace, preserve existing edits, and update the change log and verification here before handing back.

This README is the handoff record. It covers the changes in this workspace from the factory simulation onward. The working tree also contains earlier edits to the ROS package, so check the current files before assuming the older fleet layout still applies.

## Run the current setup

See [commands.md](commands.md) for the three terminal commands to run the Robo Gazebo room, ROS web control relay and dashboard. See the [website README](website/README.md) for static and portable builds and browser tests. Earlier change log entries describe the previous robot and its retired package.

## Change log

See [CHANGELOG.md](CHANGELOG.md) for the full history of workspace changes (including the split of `robo_bot` into `robo_description`, `robo_gazebo`, `robo_control`, and `robo_bringup`, plus earlier `linekart` and `website` entries).

## Current scope

Robo can be operated via the desktop teach pendant or the browser dashboard when Gazebo and the web control relay are running. The standalone explorer and simplified MuJoCo simulation can run without ROS. The furnished room simulation is available through Gazebo.
