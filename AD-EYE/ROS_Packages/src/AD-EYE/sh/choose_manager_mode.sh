#!/usr/bin/env bash
# Choose settings and print a command. This script never starts ROS or sends commands.
set -euo pipefail

readonly -a SWITCHES=(
    enable_steering_proxy enable_acceleration_proxy
    enable_steering_faults enable_acceleration_faults
    enable_lidar_path enable_gnss_path enable_trajectory_proxy
    enable_cyclist_preview enable_cyclist_control
    enable_goal_stop_monitor enable_goal_stop enable_manual_recovery
    record_physical_commands use_recorded_steering use_recorded_acceleration
    enable_physical_fault_timeout enable_vehicle_recovery_monitor
)
readonly -a TITLES=(
    'Steering proxy' 'Acceleration proxy'
    'Steering faults' 'Acceleration faults'
    'LiDAR fault path' 'GNSS fault path - GPS required' 'Trajectory proxy'
    'Road-user preview' 'Road-user live controls'
    'Goal-stop information monitor' 'Automatic goal stopping' 'Manual software recovery'
    'Record physical commands' 'Use replay steering' 'Use replay acceleration'
    'Automatic actuator-fault expiry' 'Recovery information monitor'
)
declare -A settings=()
declare -a choices=()
random_delay=false
random_progress=false

reset_settings() {
    local mode=$1 key
    for key in "${SWITCHES[@]}"; do settings[$key]=false; done
    settings[enable_physical_fault_timeout]=true
    settings[enable_vehicle_recovery_monitor]=true
    random_delay=false
    random_progress=false
    if [[ $mode != base ]]; then
        for key in enable_steering_proxy enable_acceleration_proxy \
            enable_steering_faults enable_acceleration_faults \
            enable_lidar_path enable_gnss_path enable_trajectory_proxy; do
            settings[$key]=true
        done
    fi
    if [[ $mode == all ]]; then
        for key in enable_cyclist_preview enable_cyclist_control \
            enable_goal_stop_monitor enable_goal_stop enable_manual_recovery; do
            settings[$key]=true
        done
        random_delay=true
        random_progress=true
    fi
}

parse_choices() {
    local input=$1 minimum=$2 maximum=$3 item
    local pattern='^[[:space:]]*[0-9]+[[:space:]]*(,[[:space:]]*[0-9]+[[:space:]]*)*$'
    local -a entries=()
    local -A seen=()
    choices=()
    if [[ ! $input =~ $pattern ]]; then
        printf 'Use numbers separated by commas, for example: 2,3,9\n'
        return 1
    fi
    input=${input//[[:space:]]/}
    IFS=',' read -r -a entries <<< "$input"
    for item in "${entries[@]}"; do
        if [[ ! $item =~ ^(0|[1-9][0-9]?)$ ]] || (( item < minimum || item > maximum )); then
            printf 'Unknown option: %s. Use numbers from %s to %s.\n' "$item" "$minimum" "$maximum"
            choices=()
            return 1
        fi
        # Repeated numbers count once, rather than switching an option twice.
        if [[ -z ${seen[$item]:-} ]]; then
            choices+=("$item")
            seen[$item]=yes
        fi
    done
}

show_main_menu() {
    printf '\n%s\n' '===================================================================='
    printf '%s\n' '              AD-EYE MANAGER COMMAND BUILDER'
    printf '%s\n' '===================================================================='
    printf '%s\n' 'Only prints a command. Nothing is launched, injected, or saved.'
    printf '\n%s\n' 'DEFAULT ON: steering/acceleration/trajectory proxies;'
    printf '%s\n' 'steering/acceleration faults; LiDAR and GNSS fault paths.'
    printf '%s\n' 'Other commands are always available; no extra switch exists.'
    printf '%s\n' 'Live inputs, fault expiry ON, recovery information ON.'
    printf '%s\n' 'Automatic goal stopping, road-user live trials, recording OFF.'
    printf '\n%s\n' 'Selections below ADD features to these defaults.'
    printf '%s\n' 'Use Detailed mode to turn individual defaults OFF.'
    printf '\n%s\n' '  1) Detailed mode - all individual switches'
    printf '\n%s\n' 'FAULT AND SCENARIO PANELS'
    printf '%s\n' '  2) Steering Faults [ON]'
    printf '%s\n' '     {enable_steering_proxy, enable_steering_faults}'
    printf '%s\n' '  3) Acceleration Faults [ON]'
    printf '%s\n' '     {enable_acceleration_proxy, enable_acceleration_faults}'
    printf '%s\n' '  4) GNSS + LiDAR Faults - LiDAR [ON] {enable_lidar_path}'
    printf '%s\n' '  5) GNSS + LiDAR Faults - GNSS [ON] {enable_gnss_path}'
    printf '%s\n' '     GPS required for GNSS tests.'
    printf '%s\n' '  6) Trajectory Faults [ON] {enable_trajectory_proxy}'
    printf '%s\n' '  7) Road-user Scenarios - Preview {enable_cyclist_preview}'
    printf '%s\n' '  8) Road-user Scenarios - Preview + Live {enable_cyclist_control}'
    printf '%s\n' '  9) Random Delay Faults {selected fault backends; no extra switch}'
    printf '%s\n' ' 10) Random Goal Progress Faults'
    printf '%s\n' '     {selected fault backends, enable_goal_stop_monitor}'
    printf '%s\n' ' 11) Fault Injection - Other commands [AVAILABLE] {no extra switch}'
    printf '\n%s\n' 'SUPPORTING PANELS'
    printf '%s\n' ' 12) Goal Stop - Information only {enable_goal_stop_monitor}'
    printf '%s\n' ' 13) Goal Stop - Automatic stopping {enable_goal_stop}'
    printf '%s\n' ' 14) Vehicle Recovery'
    printf '%s\n' '     {enable_manual_recovery, enable_vehicle_recovery_monitor}'
    printf '%s\n' '     Test Configuration is included by the configured launcher.'
    printf '%s\n' '     Fault Guide and Live Topic Viewer need no extra switch.'
    printf '\n%s\n' ' 15) EVERYTHING - all physical fault/scenario backends + goal stop'
    printf '%s\n' '     Includes GNSS, preview/live road users and manual recovery.'
    printf '%s\n' '     Does not start recording or select replay inputs.'
    printf '\n%s\n' '  0) Base manager command - no optional fault backends'
    printf '%s\n' '  q) Quit'
    printf '%s\n' '  Enter alone: print the default command.'
    printf '%s\n' 'Examples: 8,12 = add road-user controls and goal information.'
    printf '%s\n' '          9,10 = prepare both random-fault panels.'
    printf '%s\n' 'Use 0, 1, or 15 alone. Simulation uses a separate launcher.'
    printf '\nChoose numbers separated by commas, then press Enter:\n> '
}

show_detailed_menu() {
    local index key state
    printf '\n%s\n' '======================= DETAILED MODE ======================='
    printf '%s\n' 'Numbers SWITCH the listed settings ON/OFF once.'
    printf '%s\n' 'Type all changes on one line; Enter prints the resulting command.'
    printf '%s\n' 'Enter alone keeps the displayed settings. b = back; q = quit.'
    printf '\n'
    for index in "${!SWITCHES[@]}"; do
        key=${SWITCHES[$index]}
        state=OFF
        if [[ ${settings[$key]} == true ]]; then state=ON; fi
        printf ' %2d) [%3s] %s\n' "$((index + 1))" "$state" "${TITLES[$index]}"
        printf '           {%s:=%s}\n' "$key" "${settings[$key]}"
    done
    printf '\n%s\n' 'Faults and replay need their axis proxy; dependencies are added.'
    printf '%s\n' 'To turn a proxy OFF, also turn OFF its faults and replay input.'
    printf 'Change numbers (comma-separated):\n> '
}

detailed_menu() {
    local input item key
    while true; do
        show_detailed_menu
        if ! IFS= read -r input; then return 2; fi
        case $input in
            b|B) return 1 ;;
            q|Q) return 2 ;;
        esac
        if [[ -z ${input//[[:space:]]/} ]]; then return 0; fi
        if ! parse_choices "$input" 1 "${#SWITCHES[@]}"; then continue; fi
        for item in "${choices[@]}"; do
            key=${SWITCHES[$((item - 1))]}
            if [[ ${settings[$key]} == true ]]; then settings[$key]=false
            else settings[$key]=true; fi
        done
        return 0
    done
}

apply_panel() {
    case $1 in
        2) settings[enable_steering_proxy]=true; settings[enable_steering_faults]=true ;;
        3) settings[enable_acceleration_proxy]=true; settings[enable_acceleration_faults]=true ;;
        4) settings[enable_lidar_path]=true ;;
        5) settings[enable_gnss_path]=true ;;
        6) settings[enable_trajectory_proxy]=true ;;
        7) settings[enable_cyclist_preview]=true ;;
        8) settings[enable_cyclist_control]=true ;;
        9) random_delay=true ;;
        10) random_progress=true; settings[enable_goal_stop_monitor]=true ;;
        11) printf '\nOther commands already use the manager; no extra switch added.\n' ;;
        12) settings[enable_goal_stop_monitor]=true ;;
        13) settings[enable_goal_stop]=true ;;
        14) settings[enable_manual_recovery]=true; settings[enable_vehicle_recovery_monitor]=true ;;
    esac
}

add_dependencies() {
    local axis proxy faults recorded
    for axis in steering acceleration; do
        proxy=enable_${axis}_proxy
        faults=enable_${axis}_faults
        recorded=use_recorded_${axis}
        if [[ ${settings[$faults]} == true || ${settings[$recorded]} == true ]] && [[ ${settings[$proxy]} != true ]]; then
            settings[$proxy]=true
            printf 'Added dependency: %s:=true (needed for %s faults/replay).\n' "$proxy" "$axis"
        fi
    done
    if [[ ${settings[enable_goal_stop]} == true ]]; then
        settings[enable_goal_stop_monitor]=true
    fi
}

print_command() {
    local key
    local -a command=(roslaunch adeye manager_real_world_configured.launch)
    printf '\n===================== COMMAND SUMMARY =====================\n'
    add_dependencies
    printf 'Other commands: available; no fault is applied by this selection.\n'
    printf 'Actuator fault expiry: %s\n' "${settings[enable_physical_fault_timeout]}"
    if [[ ${settings[enable_gnss_path]} == true ]]; then
        printf 'NOTE: GNSS tests need a usable GPS/GNSS input stream.\n'
    fi
    if [[ ${settings[use_recorded_steering]} == true || ${settings[use_recorded_acceleration]} == true ]]; then
        printf 'NOTE: Play the bag separately; remap each selected recorded input:\n'
        if [[ ${settings[use_recorded_steering]} == true ]]; then
            printf '  /steering_requested_phy:=/replay/steering_requested_phy\n'
        fi
        if [[ ${settings[use_recorded_acceleration]} == true ]]; then
            printf '  /acceleration_requested_phy:=/replay/acceleration_requested_phy\n'
        fi
    fi
    if [[ $random_delay == true || $random_progress == true ]]; then
        printf 'Random panels use the selected actuator/sensor fault backends.\n'
        printf 'Choose and schedule the actual fault in Foxglove after launch.\n'
    fi
    if [[ $random_progress == true ]]; then
        printf 'Goal-progress scheduling uses goal/pose data.\n'
    fi
    for key in "${SWITCHES[@]}"; do command+=("$key:=${settings[$key]}"); done
    printf '\nCopy and edit this ONE-LINE command, then run it yourself:\n\n'
    printf '%s' "${command[0]}"
    printf ' %s' "${command[@]:1}"
    printf '\n\nNothing was started. No saved configuration was changed.\n'
}

main() {
    local input item exclusive result
    if (( $# > 1 )); then printf 'Use only one command-line option.\n' >&2; return 2; fi
    reset_settings defaults
    case ${1:-} in
        --defaults) print_command; return ;;
        --all) reset_settings all; print_command; return ;;
        --base) reset_settings base; print_command; return ;;
        --help|-h)
            printf 'Usage: bash choose_manager_mode.sh [--defaults|--all|--base]\n'
            printf 'Without arguments: interactive menus. Always prints only; never launches.\n'
            return ;;
        '') ;;
        *) printf 'Unknown argument. Use --help.\n' >&2; return 2 ;;
    esac
    while true; do
        show_main_menu
        if ! IFS= read -r input; then printf '\nCancelled; no command generated.\n'; return; fi
        case $input in q|Q) return ;; esac
        if [[ -z ${input//[[:space:]]/} ]]; then print_command; return; fi
        if ! parse_choices "$input" 0 15; then continue; fi
        exclusive=false
        for item in "${choices[@]}"; do
            if [[ $item == 0 || $item == 1 || $item == 15 ]]; then exclusive=true; fi
        done
        if [[ $exclusive == true && ${#choices[@]} != 1 ]]; then
            printf 'Use 0 (Base), 1 (Detailed), or 15 (Everything) alone.\n'
            continue
        fi
        case ${choices[0]} in
            0) reset_settings base; print_command; return ;;
            15) reset_settings all; print_command; return ;;
            1)
                if detailed_menu; then print_command; return
                else result=$?; fi
                if [[ $result == 1 ]]; then continue; fi
                printf '\nCancelled; no command generated.\n'
                return ;;
        esac
        for item in "${choices[@]}"; do apply_panel "$item"; done
        print_command
        return
    done
}

if [[ ${BASH_SOURCE[0]} == "$0" ]]; then main "$@"; fi
