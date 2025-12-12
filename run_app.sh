#!/bin/bash
gnome-terminal -- bash -c "echo 'Running Board Extension AMR...'; sudo ./Board_Extension_AMR/build/Board_Extension_AMR; exec bash"

gnome-terminal -- bash -c "echo 'Running PGV100R...'; sudo ./pgv100r/build/pgv100r; exec bash"

sleep 5

gnome-terminal -- bash -c "echo 'Running amr...'; ./amr/build/amr; exec bash"

sleep 2

gnome-terminal -- bash -c "echo 'Running server amr...'; ./server_amr/build/server_amr; exec bash"

