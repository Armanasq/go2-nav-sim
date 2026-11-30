# /skill_state, 10 Hz and on every change: who owns the actuators and what it is doing.
builtin_interfaces/Time stamp   # simulated time
string owner                    # locomotion | skill | recovery | manual
string skill                    # the active goal's skill, '' when none
string phase                    # idle | stopping | running | holding | recovering | latched
float64 elapsed                 # s (sim) since the active goal started executing
string last_skill
string last_status              # status of the last finished goal (ExecuteSkill result.status)
string last_reason
