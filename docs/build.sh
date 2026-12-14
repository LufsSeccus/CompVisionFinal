#!/bin/sh
# Rebuild ros_topics.pdf (needs graphviz and poppler-utils).
set -e
cd "$(dirname "$0")"
tmp=$(mktemp -d)
trap 'rm -r "$tmp"' EXIT
dot -Tpdf ros_topic_tree.dot -o "$tmp/1.pdf"
dot -Tpdf ros_node_graph.dot -o "$tmp/2.pdf"
pdfunite "$tmp/1.pdf" "$tmp/2.pdf" ros_topics.pdf
