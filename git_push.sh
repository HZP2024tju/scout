# !/bin/bash

git init
git branch -m main
git add .
git commit -m "2026.12.20"
git remote add nerd git@github.com:HZP2024tju/scout.git -f
git push --set-upstream nerd main -f