#!/usr/bin/env bash
# Installation locale pour le client GOG de Sabre Squadron.
set -euo pipefail
cd "$(dirname "$0")"
dir="$HOME/Games/gog/hidden-dangerous-2-courage-under-fire/drive_c/GOG Games/Hidden and Dangerous 2"
game="${HD2_DIR:-$dir}"
name=HD2.RagdollOverhaul
target="$game/scripts"
src="dist/scripts"
digest=1eebde4710f800f712a05b1ecee2ba862c144f478df89b58e54c912e857ee78c
error() { printf '%s\n' "$*" >&2; exit 1; }
known_config() {
    local preset
    for preset in "$src/$name.ini" dist/profiles/{observation,expressif}.ini; do
        if cmp -s "$preset" "$target/$name.ini"; then return 0; fi
    done
    return 1
}
verify_target() {
    [[ -f "$game/HD2_SabreSquadron.exe" && -f "$game/d3d8.dll" && -d "$target" ]] ||
      error "Client, chargeur ou dossier scripts introuvable. Vérifier HD2_DIR."
    local hash
    hash=$(sha256sum "$game/HD2_SabreSquadron.exe")
    [[ "${hash%% *}" == "$digest" ]] || error "Version du jeu incompatible."
}
case "${2:-naturel}" in
    naturel) settings="$src/$name.ini" ;;
    observation|expressif) settings="dist/profiles/$2.ini" ;;
    *) error "Profils disponibles — naturel, observation, expressif" ;;
esac
case "${1:-}" in
  install)
    verify_target
    for ext in asi ini; do
      file="$target/$name.$ext"
      [[ ! -e "$file" && ! -L "$file" ]] || error "Fichier existant conservé : $file"
      [[ -s "$src/$name.$ext" ]] || error "Distribution incomplète."
    done
    # Link complete temporary files without ever replacing a user's file.
    tmp=$(mktemp -d "$target/.ragdoll-XXXXXXXX")
    trap 'rm -f -- "$tmp/$name.asi" "$tmp/$name.ini"; rmdir "$tmp"' EXIT
    cp "$src/$name.asi" "$tmp/"
    cp "$settings" "$tmp/$name.ini"
    ln -T "$tmp/$name.ini" "$target/$name.ini"
    if ! ln -T "$tmp/$name.asi" "$target/$name.asi"; then
      if [[ "$tmp/$name.ini" -ef "$target/$name.ini" ]]; then rm -- "$target/$name.ini"; fi
      error "Installation interrompue."
    fi
    printf 'Plugin installé pour le solo dans %s\n' "$target"
    ;;
  upgrade)
    verify_target
    [[ -s "$src/$name.asi" && -s "$settings" ]] || error "Distribution incomplète."
    if [[ -f "$target/$name.ini" ]] && ! known_config; then
      mkdir -p backups
      bak="backups/$name.ini.$(date +%Y%m%d-%H%M%S)"
      cp -- "$target/$name.ini" "$bak"
      printf 'Ancienne configuration sauvegardée dans %s\n' "$bak"
    fi
    tmp=$(mktemp -d "$target/.ragdoll-XXXXXXXX")
    trap 'rm -f -- "$tmp/$name.asi" "$tmp/$name.ini"; rmdir "$tmp"' EXIT
    cp "$src/$name.asi" "$tmp/$name.asi"
    cp "$settings" "$tmp/$name.ini"
    mv -T "$tmp/$name.asi" "$target/$name.asi"
    mv -T "$tmp/$name.ini" "$target/$name.ini"
    printf 'Plugin mis à jour (profil %s) dans %s\n' "${2:-naturel}" "$target"
    ;;
  profile)
    cmp -s "$src/$name.asi" "$target/$name.asi" || error "Version absente ou différente."
    [[ ! -L "$target/$name.ini" ]] && known_config ||
      error "Configuration personnalisée conservée. Sauvegarder puis remplacer manuellement l’INI."
    tmp=$(mktemp "$target/.ragdoll-XXXXXXXX")
    trap 'rm -f -- "$tmp"' EXIT
    cp "$settings" "$tmp"
    mv -T "$tmp" "$target/$name.ini"
    printf 'Profil sélectionné — %s\n' "${2:-naturel}"
    ;;
  remove)
    cmp -s "$src/$name.asi" "$target/$name.asi" ||
      error "Plugin absent ou différent de cette version. Aucun fichier supprimé."
    rm -- "$target/$name.asi"
    if known_config; then
      rm -- "$target/$name.ini"
    else
      printf '%s\n' "Configuration personnalisée conservée."
    fi
    printf '%s\n' "Plugin retiré. Le journal éventuel reste dans scripts."
    ;;
  *) error "Fermer le jeu, puis utiliser ./installer.sh install|upgrade [profil], profile [profil] ou remove" ;;
esac
